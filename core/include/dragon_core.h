/*
 * dragon_core.h — autonomy core for the Dragon phone-carrying camera drones.
 *
 * Plain C ABI so the same compiled logic runs inside the iOS app (Swift
 * imports this header directly) and inside the Linux simulation rig (Python
 * ctypes).  No dynamic allocation after dr_core_create(), no I/O, no clocks:
 * the caller supplies time, so runs are deterministic and replayable.
 *
 * Division of labour
 *   phone app   : camera, person detection, pixel -> ray conversion, MAVLink I/O
 *   this core   : subject tracking (EKF), shot planning, flight plans, coming back, obstacle memory, safety envelope
 *   ArduPilot   : stabilisation, velocity/position control, failsafes
 *
 * Conventions
 *   - SI units, radians, seconds.  Angles wrap to (-pi, pi].
 *   - World frame: local NED with origin at home (x north, y east, z DOWN).
 *     "height" values are positive UP and are relative to the stated datum.
 *     ArduPilot's LOCAL_POSITION_NED counts from the EKF origin instead: the
 *     caller subtracts HOME_POSITION (x, y, z) before passing positions in.
 *   - Image measurements are *normalised tangent coordinates* of the active
 *     camera, already undistorted and turned upright for the way the sensor is
 *     mounted (0/90/180/270 deg):
 *         xn = (px - cx) / fx   (+ right),   yn = (py - cy) / fy   (+ down)
 *     so the core never needs lens intrinsics.  Use the picture as the sensor
 *     sees it, with its roll in dr_camera_attitude.  (A picture levelled by the
 *     app works too, but then with roll = 0; never mix the two.)
 *   - All timestamps are on one monotonic clock chosen by the caller.
 *   - Not thread-safe: make all calls on one core from one serial queue.
 *   - Non-finite or absurd inputs are ignored; no output is ever NaN or inf,
 *     except where a field of dr_mission_status says so.
 */
#ifndef DRAGON_CORE_H
#define DRAGON_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DR_CORE_ABI_VERSION 3

typedef struct { double x, y, z; } dr_vec3;

/* ---------------------------------------------------------------- inputs */

/* Vehicle state from the flight controller (LOCAL_POSITION_NED + ATTITUDE).
 * The two messages carry different times: send one state per ATTITUDE, with the
 * position moved to that time using the velocity. */
typedef struct {
    double  t;            /* time the state was valid */
    dr_vec3 pos;          /* NED position, m */
    dr_vec3 vel;          /* NED velocity, m/s */
    double  roll, pitch, yaw;
    double  agl;          /* height above the ground below, m (rangefinder); NaN = unknown.  0.05 or less means the same.  A reading that does
                             not follow when the vehicle rises or sinks is not used either, see DR_EVT_RANGEFINDER */
    int32_t armed;        /* non-zero when motors are armed */
    int32_t guided;       /* non-zero when the autopilot accepts our setpoints */
} dr_vehicle_state;

/* Camera attitude from the phone's own IMU (it rides on a tilt cradle behind
 * vibration isolators, so its attitude differs from the vehicle's). */
typedef struct {
    double t;
    double elevation;     /* optical axis above the horizon, rad (down is negative) */
    double roll;          /* rotation about the optical axis, rad (+ clockwise seen from behind) */
    double yaw;           /* optical axis azimuth, rad from north; NaN = derive from the vehicle's yaw and the roll above, which is
                             what a cradle that only tilts allows.  Looking down steeply the roll decides about it: always pass it */
} dr_camera_attitude;

/* One person detection in one video frame. */
typedef struct {
    double xn_min, yn_min, xn_max, yn_max;  /* bounding box, tangent coordinates */
    double confidence;                      /* 0..1 from the detector */
    double appearance;                      /* 0..1 similarity to the locked subject, 0.5 = cannot tell; NaN = unknown.  Between two comparisons
                                               repeat the last result for that person, for 1 s at most; NaN only for somebody never compared, or
                                               the core may take somebody close beside them for the subject in between.  It decides who may be
                                               the subject after more than 0.5 s out of sight: from 0.6 on anybody who can have walked there by
                                               then; below 0.4 nobody; in between, or unknown, only somebody within 5 m of the way on which the
                                               subject was.  After coast_time it takes three pictures in a row, for a score in between half a
                                               second of them, and unless it is 0.6 or more nobody else may come into question.
                                               There is a second look whenever somebody else may have taken their place: after more than 0.5 s out of
                                               sight, while another box overlaps theirs that by its size is less than 5 m nearer or farther away, and
                                               after any missed picture if somebody of about their size was within a body height of them in the picture
                                               in the last second.  From then on whoever falls below 0.4 on average (over 0.5 s) is given up again, and
                                               so is whoever scores 0.15 less than somebody else there who has 0.6 or more (over 1 s): for 2.5 s, and on
                                               until they have 0.6 or more themselves, but no longer than 12 s.  Compare often in that time.
                                               Below appearance_min it is not the subject, not even in plain view */
    double range_m;                         /* direct range to subject (LiDAR/depth); NaN = none */
    double range_sigma_m;                   /* 1-sigma of range_m */
    int32_t truncated;                      /* bit0 left, bit1 top, bit2 right, bit3 bottom edge of frame cut the box */
} dr_detection;

/* ------------------------------------------------------- shot description */

typedef enum {
    DR_AZ_WORLD  = 0,  /* azimuth is a compass bearing from the subject */
    DR_AZ_COURSE = 1,  /* azimuth is relative to the subject's direction of travel: 0 = ahead, pi = behind */
    DR_AZ_FREE   = 2   /* keep whatever azimuth the vehicle has; move only radially and vertically */
} dr_azimuth_ref;

/*
 * Every shot is a "station" in cylindrical coordinates around the subject
 * (distance, height, azimuth) plus constant rates.  Examples:
 *   follow  : COURSE, azimuth = pi           orbit : WORLD, azimuth_rate != 0
 *   dronie  : FREE, distance_rate > 0, height_rate > 0, duration 8 s
 *   tripod  : hold_position = 1 (vehicle stays put, only yaw and tilt track)
 * Rates pause while the subject is not tracked or the command is not valid.
 * Until dr_core_set_shot() is called the shot is a tripod.
 * Velocity commands are smoothed (0.4 s) and slew-limited, so a new shot starts and ends softly.
 */
typedef struct {
    int32_t azimuth_ref;      /* dr_azimuth_ref */
    int32_t hold_position;    /* non-zero: do not translate, only aim (but still back off at min_distance) */
    double  distance;         /* horizontal distance to subject, m (NaN = keep current).  Flown wider, with DR_LIM_MIN_DISTANCE
                                 set, while the subject moves away fast (room to stop) or gusts could push the drone closer, and with
                                 DR_LIM_CAM_RANGE set where the cradle could not look down steeply enough to have them in the picture. */
    double  height;           /* vehicle height above the subject's feet, m (NaN = keep current) */
    double  azimuth;          /* rad (NaN = keep current) */
    double  distance_rate;    /* m/s */
    double  height_rate;      /* m/s */
    double  azimuth_rate;     /* rad/s */
    double  duration;         /* s; rates apply for this long, then the station holds. 0 = rates apply forever */
    double  frame_x, frame_y; /* where the subject's centre should sit in the horizon-levelled image, tangent coordinates */
} dr_shot;

/* Safety envelope around the *estimated* subject.  Keep-out, geofence, ceiling
 * and ground limits override the acceleration limits.  If they contradict each
 * other: max_alt_above_home before everything else, keep-out before geofence,
 * min_agl before max_height, but only by up to 0.7 * min_agl. */
typedef struct {
    double min_distance;          /* keep-out radius around the subject, m (never fly over the person); stations stay 15 % outside it.  Around
                                     everybody else in the picture as well, and until 10 s after they stood there last, or walked 3 s ago */
    double max_distance;          /* m */
    double min_height;            /* above the subject's feet, m; way-points: above the ground below as well */
    double max_height;            /* m above the subject's feet or the ground below, whichever is higher (above home while neither is known);
                                     for way-points as well as for shots.  A climb slows down so that it ends there */
    double max_alt_above_home;    /* hard ceiling, m.  The defaults (S 55, L 105) stay 5 m below the flight controller's own fence:
                                     the app may lower this, but must never raise it */
    double max_radius_from_home;  /* geofence radius, m */
    double max_speed_xy;          /* m/s */
    double max_speed_up;          /* m/s */
    double max_speed_down;        /* m/s */
    double min_agl;               /* ground clearance, m; needs dr_vehicle_state.agl */
    double max_accel;             /* m/s^2, horizontal commanded-velocity slew limit; at most ArduPilot's WP_ACC, which also needs
                                     PSC_NE_JERK >= 3 * WP_ACC or the vehicle answers late */
    double max_accel_z;           /* m/s^2, vertical; at most WP_ACC_Z */
    double max_yaw_rate;          /* rad/s */
    double cam_elevation_min;     /* rad, most downward tilt the cradle allows, relative to the airframe.  Default -70 deg; set what the
                                     bench test confirmed.  Steep shots stand off as far as this asks for */
    double cam_elevation_max;     /* rad, most upward tilt, relative to the airframe; default +50 deg */
    double max_cam_rate;          /* rad/s */
    double max_tilt;              /* rad, lean limit set in the autopilot (ATC_ANGLE_MAX) */
} dr_limits;

/* Tunables with defaults from dr_default_config(). */
typedef struct {
    double subject_height;        /* m, standing height of the person */
    double subject_height_sigma;  /* relative 1-sigma of subject_height including detector box bias (0.06 = 6 %) */
    double subject_accel_sigma;   /* 1-sigma change of the subject's velocity in one second, m/s */
    double bearing_sigma;         /* rad, 1-sigma of box-centre direction in one frame */
    double size_sigma_rel;        /* relative 1-sigma of apparent height in one frame (0.08 = 8 %) */
    double gate_sigma;            /* association gate, in sigmas */
    double appearance_min;        /* a detection with lower appearance is never the subject */
    double coast_time;            /* s without detections before SEARCHING */
    double lost_time;             /* s without detections before LOST */
    double pos_gain;              /* 1/s, station position error -> velocity */
    double vel_feedforward;       /* 0..1, fraction of subject velocity fed forward */
    double yaw_gain;              /* 1/s */
    double cam_gain;              /* 1/s, smoothing of the cradle target */
    double course_min_speed;      /* m/s, below this the subject's course is frozen */
    dr_limits limits;
    /* obstacles */
    double vehicle_radius;        /* m, centre to prop tip + margin */
    double obstacle_margin;       /* m, clearance kept between the vehicle's radius and any obstacle point */
    double obstacle_radius;       /* m, default half-width of an obstacle point */
    double obstacle_self_radius;  /* m, ignore points closer than this to the vehicle centre (own airframe) */
    double obstacle_memory;       /* s a point is remembered after it was last seen; at least 60 s while the vehicle is above something
                                     that it flies over */
    double obstacle_brake;        /* m/s^2, braking for an obstacle.  From speed v the vehicle needs v * obstacle_react +
                                     v^2 / (2 * obstacle_brake) m to stop; measured, so not to be confused with max_accel (comfort) */
    double obstacle_ground;       /* m, points lower than this above the ground under the vehicle are ground, not obstacles */
    double sense_range;           /* m, reach of the all-round ring of distance sensors (source 0); 0 (default) = not fitted.  By day it is
                                     0.3 m, less than the clearance: nothing that is planned rests on it then */
    double depth_range;           /* m, reach of the forward depth sensor along the camera axis (source 1); 0 = none */
    double depth_half_fov;        /* rad, half field of view of that sensor */
    /* coming back */
    double return_distance;       /* m from the person where "come back" ends (>= 1.15 * min_distance) */
    double return_height;         /* m above the person's feet at the end of a return */
    double return_speed;          /* m/s */
    double search_time;           /* s to look around before giving up */
    double stuck_time;            /* s without progress before trying the next way round */
    double scan_range;            /* m, reach of the 360-degree planar scanner (source 3); 0 = none.  Its plane is fixed to the airframe and
                                     lies above the rest of the vehicle, see scan_height: a hedge or a fence that ends between the two is
                                     seen only while the vehicle leans the way it flies.  Where the wind keeps it from that it nods */
    double obstacle_react;        /* s from the moment a sensor sees something until the vehicle brakes with obstacle_brake: the age of
                                     the reading, the link and the flight controller together */
    int32_t careful;              /* non-zero (default): anything may stand anywhere.  The vehicle flies no faster than it can stop within the
                                     reach of the sensors that see that way, vehicle_radius + obstacle_margin short of what they may see,
                                     or within the space where it has already been; where neither helps it holds, with DR_LIM_OBSTACLE.
                                     0 = "open field": the owner declares the space free.  What the sensors report is avoided all the same */
    double careful_ceiling;       /* m above the person's feet.  Nothing on the vehicle looks up: when careful it climbs at its usual speed
                                     up to here and no higher, with DR_LIM_CAREFUL_CEILING, until the owner releases more height by a
                                     larger number.  Default: S 3 m, L 5 m, not less than the height of the take-off, which must not go
                                     beyond it either.
                                     max_height and max_alt_above_home hold all the same */
    double scan_height;           /* m, of the scanner's plane above the lowest point of the vehicle */
    double scan_lean;             /* rad by which the scanner's beam may rise above that plane, all round; its data sheet allows 0.5 to 2 deg */
} dr_config;

/* ---------------------------------------------------------------- outputs */

typedef enum {
    DR_TRACK_IDLE      = 0,  /* no subject locked */
    DR_TRACK_TRACKING  = 1,
    DR_TRACK_COASTING  = 2,  /* brief dropout, flying on prediction */
    DR_TRACK_SEARCHING = 3,  /* out of sight: a shot goes on around the place where they should be, the camera sweeps around it */
    DR_TRACK_LOST      = 4   /* stopped; caller should alert the pilot and land or return */
} dr_track_status;

enum {  /* bits of dr_command.limit_flags: which limits are shaping the command */
    DR_LIM_MIN_DISTANCE = 1 << 0,   /* the circle around the person: not into it, and inside it never down on to them */
    DR_LIM_MAX_DISTANCE = 1 << 1,
    DR_LIM_HEIGHT       = 1 << 2,
    DR_LIM_CEILING      = 1 << 3,
    DR_LIM_GEOFENCE     = 1 << 4,
    DR_LIM_SPEED        = 1 << 5,
    DR_LIM_ACCEL        = 1 << 6,
    DR_LIM_YAW_RATE     = 1 << 7,
    DR_LIM_CAM_RANGE    = 1 << 8,   /* the cradle is at its stop, or a steep shot stands off because of it */
    DR_LIM_GROUND       = 1 << 9,
    DR_LIM_OBSTACLE     = 1 << 10,  /* an obstacle, or it goes no faster along its way than it can see */
    DR_LIM_TILT         = 1 << 11,  /* wind uses up the lean limit: slower */
    DR_LIM_CAREFUL_CEILING = 1 << 12, /* set together with DR_LIM_HEIGHT, or with DR_EVT_BLOCKED: only careful_ceiling keeps the vehicle from
                                       going higher, for a shot, a way-point or over an obstacle.  Tell the owner how to release more */
    DR_LIM_CAREFUL_SINK = 1 << 13,  /* careful: it goes down more slowly than asked, because only the rangefinder looks there.  No reason to worry */
    DR_LIM_NOD          = 1 << 14,  /* careful: it speeds up and slows down for a moment so that the scanner sees the whole height of its way */
    DR_LIM_BYSTANDER    = 1 << 15   /* the same circle around somebody else who is or was in the picture: it waits, goes round them or gives way */
};

enum {  /* bits of dr_command.events: raised for one step only */
    DR_EVT_ITEM_CHANGED  = 1 << 0,
    DR_EVT_PLAN_DONE     = 1 << 1,
    DR_EVT_ARRIVED       = 1 << 2,
    DR_EVT_RETURN_FAILED = 1 << 3,
    DR_EVT_BLOCKED       = 1 << 4,  /* no way round found; holding */
    DR_EVT_WIND_LIMIT    = 1 << 5,
    DR_EVT_RANGEFINDER   = 1 << 6   /* agl does not follow the vehicle when that rises or sinks: a dirty or stuck rangefinder.  It is not
                                       used until it does again.  Tell the owner to land and to clean it */
};

typedef struct {
    double  t;
    int32_t status;           /* dr_track_status */
    dr_vec3 pos;              /* subject feet, NED m */
    dr_vec3 vel;              /* NED m/s */
    double  pos_sigma;        /* 1-sigma horizontal position uncertainty in the worst direction, m */
    double  range;            /* slant range camera -> subject centre, m */
    double  course;           /* subject direction of travel, rad from north; towards the vehicle until the subject has walked */
    double  time_since_seen;  /* s */
} dr_subject;

/* What to send to the autopilot (velocity + yaw-rate setpoint) and the cradle. */
typedef struct {
    double   t;
    int32_t  valid;           /* 0: send nothing; the autopilot's own timeout stops the vehicle */
    dr_vec3  vel;             /* NED velocity setpoint, m/s */
    double   yaw_rate;        /* rad/s */
    double   cam_elevation;   /* cradle target: optical axis above horizon, rad */
    double   cam_rate;        /* rad/s feed-forward for the cradle */
    uint32_t limit_flags;
    /* Where the subject's centre is in the live image at time t, roll included (for the UI overlay). */
    double   pred_xn, pred_yn;
    int32_t  mode;            /* dr_mode in force */
    int32_t  events;          /* DR_EVT_* raised by this step */
} dr_command;

/* ------------------------------------------------------------- obstacles */

typedef enum {
    DR_FRAME_NED    = 0,  /* world, same datum as dr_vehicle_state.pos */
    DR_FRAME_BODY   = 1,  /* x forward, y right, z down, origin at the vehicle centre */
    DR_FRAME_CAMERA = 2   /* x right, y down, z along the optical axis, origin at the lens */
} dr_frame;

typedef struct {
    dr_vec3 pos;          /* m, in the frame given to dr_core_obstacles() */
    double  radius;       /* m, half-width of what this point stands for (beam footprint); 0 = use cfg.obstacle_radius */
} dr_obstacle;

enum { DR_OBS_SOURCES = 4 };  /* 0 = proximity ring, 1 = forward depth along the camera axis, 2 = rear depth,
                                 3 = 360-degree planar scanner */

/* ----------------------------------------------------- modes, flight plan */

typedef enum {
    DR_MODE_SHOT   = 0,   /* fly the current dr_shot */
    DR_MODE_PLAN   = 1,   /* run the flight plan */
    DR_MODE_RETURN = 2,   /* come back to the person */
    DR_MODE_HOLD   = 3    /* stop and hold position; camera keeps tracking */
} dr_mode;

typedef enum {
    DR_ITEM_SHOT   = 0,   /* subject-relative shot */
    DR_ITEM_PATH   = 1,   /* fly through way-points */
    DR_ITEM_WAIT   = 2,   /* hold the present station */
    DR_ITEM_RETURN = 3    /* come back to the person; the plan ends when arrived */
} dr_item_kind;

typedef enum {
    DR_AIM_SUBJECT = 0,   /* camera on the person (coasts on the last estimate when not tracked) */
    DR_AIM_POINT   = 1,   /* camera on aim_point */
    DR_AIM_AHEAD   = 2    /* camera along the direction of travel, level */
} dr_aim;

typedef enum {
    DR_PATH_WORLD   = 0,  /* way-points are NED positions (same datum as the vehicle) */
    DR_PATH_SUBJECT = 1   /* way-points are offsets from the subject's position when the item starts
                             (x north, y east, z = NED: negative is above the subject's feet) */
} dr_path_frame;

typedef struct {
    int32_t kind;         /* dr_item_kind */
    int32_t tag;          /* app-defined (e.g. 1 = record video, 2 = take photos); reported while the item runs */
    dr_shot shot;         /* DR_ITEM_SHOT */
    double  duration;     /* s.  SHOT/WAIT: time in the item; 0 = SHOT uses shot.duration, and if that is 0 too
                             the item lasts until dr_core_plan_next().  PATH, RETURN: ignored. */
    int32_t path_first;   /* DR_ITEM_PATH: index of the first way-point in the path array */
    int32_t path_count;   /* number of way-points (>= 1) */
    int32_t path_frame;   /* dr_path_frame */
    double  speed;        /* m/s along the path (clamped by limits) */
    int32_t aim;          /* dr_aim, for DR_ITEM_PATH */
    dr_vec3 aim_point;    /* NED, for DR_AIM_POINT */
} dr_plan_item;

enum { DR_PLAN_MAX_ITEMS = 64, DR_PLAN_MAX_POINTS = 512 };

typedef enum {
    DR_RET_IDLE    = 0,
    DR_RET_DIRECT  = 1,   /* person in view: fly to them */
    DR_RET_TRAIL   = 2,   /* person hidden: fly to where they were last seen, along the way they walked */
    DR_RET_SEARCH  = 3,   /* at the last known place: turn and look */
    DR_RET_ARRIVED = 4,   /* holding cfg.return_distance from the person at cfg.return_height: the app may land */
    DR_RET_FAILED  = 5    /* could not find the person: the app falls back to the flight controller's own return */
} dr_return_phase;

typedef struct {
    int32_t mode;         /* dr_mode now in force */
    int32_t item;         /* running plan item, -1 when no plan runs */
    int32_t tag;          /* that item's tag */
    double  item_elapsed; /* s */
    double  item_progress; /* 0..1 (time for SHOT/WAIT, distance for PATH) */
    int32_t return_phase; /* dr_return_phase */
    double  return_eta;   /* s, estimated time to get back to the person from here, with the speed that the sensors allow in this wind;
                             NaN = unknown */
    int32_t home_valid;   /* non-zero when home_point may be sent to the flight controller */
    dr_vec3 home_point;   /* NED: where the flight controller should return to on its own if the phone dies:
                             cfg.return_distance from the person, on the vehicle's side */
    int32_t obstacle_count;   /* points now in the obstacle memory */
    double  nearest_obstacle; /* m from the vehicle centre; NaN = none in memory */
} dr_mission_status;

/* ------------------------------------------------------------------- API */

typedef struct dr_core dr_core;

typedef enum { DR_VEHICLE_S = 0, DR_VEHICLE_L = 1 } dr_vehicle_type;

uint32_t   dr_abi_version(void);
/* sizeof of the n-th struct in this header (0 = dr_vec3 ... 8 = dr_command, 9 = dr_obstacle, 10 = dr_plan_item,
 * 11 = dr_mission_status), 0 beyond: lets a binding check its layout. */
uint32_t   dr_abi_struct_size(int32_t n);
dr_config  dr_vehicle_config(int32_t vehicle);  /* tuned limits and gains, dr_vehicle_type */
dr_config  dr_default_config(void);             /* = dr_vehicle_config(DR_VEHICLE_S), the more careful one */

/* NULL cfg = defaults.  Returns NULL only when out of memory.  Fields that make no sense are replaced by defaults. */
dr_core   *dr_core_create(const dr_config *cfg);
void       dr_core_destroy(dr_core *c);
void       dr_core_set_config(dr_core *c, const dr_config *cfg);

/* Feed sensors.  Calls may arrive in any interleaving; each carries its own time. */
void       dr_core_set_vehicle(dr_core *c, const dr_vehicle_state *s);
void       dr_core_set_camera(dr_core *c, const dr_camera_attitude *a);

/* Lock onto detections[index] as the subject (index -1 = release the lock).
 * Everybody else whom the vehicle keeps clear of stays known, also through a new lock.
 * Returns index when locked; -1 when released or refused (bad box, no vehicle or camera data for t_frame). */
int32_t    dr_core_lock(dr_core *c, double t_frame, const dr_detection *detections, int32_t count, int32_t index);

/* Per video frame: all person detections in that frame, captured at t_frame.
 * Call it for frames without detections too, and also while nobody is locked or the subject is lost: the vehicle keeps clear of everybody
 * whom it knows, of up to 12 people besides the subject (those nearest to the vehicle).  At most 64 detections are used.
 * Returns the index associated with the subject, or -1. */
int32_t    dr_core_frame(dr_core *c, double t_frame, const dr_detection *detections, int32_t count);

/* Select the shot for DR_MODE_SHOT.  Rates and duration start counting at t.  Does not change the mode. */
void       dr_core_set_shot(dr_core *c, double t, const dr_shot *shot);

/* Give the core everything one sensor saw at time t.  Points are merged into the obstacle memory and expire
 * cfg.obstacle_memory seconds after they were last seen.  count = 0 is valid and means "this sensor saw nothing", which
 * also tells the core that the sensor is alive.  Points nearer than cfg.obstacle_self_radius to the vehicle centre, on
 * the ground, or inside the subject's cylinder are ignored (the person is not an obstacle; the keep-out radius handles
 * them).  Send at most a few hundred points per call: from a depth map, the nearest point of each tile of a coarse grid.
 * A sensor that has not reported within the last 0.5 s counts as blind; see cfg.careful. */
void       dr_core_obstacles(dr_core *c, int32_t source, int32_t frame, double t, const dr_obstacle *points, int32_t count);

/* DR_MODE_SHOT continues the current shot, DR_MODE_PLAN an interrupted plan (without a plan: DR_MODE_HOLD). */
void       dr_core_set_mode(dr_core *c, int32_t mode);

/* Copy a plan in.  Returns 0 on success, a negative code if it is malformed (too long, bad indices, non-finite numbers);
 * a rejected plan leaves the old one in place.  Replacing a plan that runs stops it: DR_MODE_HOLD until it is started. */
int32_t    dr_core_set_plan(dr_core *c, const dr_plan_item *items, int32_t item_count, const dr_vec3 *path, int32_t point_count);
void       dr_core_plan_start(dr_core *c, double t);  /* DR_MODE_PLAN from item 0 */
void       dr_core_plan_next(dr_core *c);             /* skip to the next item */
void       dr_core_mission(const dr_core *c, dr_mission_status *out);

/* Run at a fixed rate (20 Hz nominal).  Never blocks. */
dr_command dr_core_step(dr_core *c, double t);
dr_subject dr_core_subject(const dr_core *c);

#ifdef __cplusplus
}
#endif
#endif /* DRAGON_CORE_H */
