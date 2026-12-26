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
 *   this core   : subject tracking (EKF), shot planning, safety envelope
 *   ArduPilot   : stabilisation, velocity/position control, failsafes
 *
 * Conventions
 *   - SI units, radians, seconds.  Angles wrap to (-pi, pi].
 *   - World frame: local NED with origin at home (x north, y east, z DOWN).
 *     "height" values are positive UP and are relative to the stated datum.
 *   - Image measurements are *normalised tangent coordinates* of the active
 *     camera, already undistorted and corrected for image rotation:
 *         xn = (px - cx) / fx   (+ right),   yn = (py - cy) / fy   (+ down)
 *     so the core never needs lens intrinsics.
 *   - All timestamps are on one monotonic clock chosen by the caller.
 */
#ifndef DRAGON_CORE_H
#define DRAGON_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DR_CORE_ABI_VERSION 1

typedef struct { double x, y, z; } dr_vec3;

/* ---------------------------------------------------------------- inputs */

/* Vehicle state from the flight controller (LOCAL_POSITION_NED + ATTITUDE). */
typedef struct {
    double  t;            /* time the state was valid */
    dr_vec3 pos;          /* NED position, m */
    dr_vec3 vel;          /* NED velocity, m/s */
    double  roll, pitch, yaw;
    int32_t armed;        /* non-zero when motors are armed */
    int32_t guided;       /* non-zero when the autopilot accepts our setpoints */
} dr_vehicle_state;

/* Camera attitude from the phone's own IMU (it rides on a tilt cradle behind
 * vibration isolators, so its attitude differs from the vehicle's). */
typedef struct {
    double t;
    double elevation;     /* optical axis above the horizon, rad (down is negative) */
    double roll;          /* rotation about the optical axis, rad (+ clockwise seen from behind) */
    double yaw;           /* optical axis azimuth, rad from north; NaN = use vehicle yaw */
} dr_camera_attitude;

/* One person detection in one video frame. */
typedef struct {
    double xn_min, yn_min, xn_max, yn_max;  /* bounding box, tangent coordinates */
    double confidence;                      /* 0..1 from the detector */
    double appearance;                      /* 0..1 similarity to the locked subject; NaN = unknown */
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
 */
typedef struct {
    int32_t azimuth_ref;      /* dr_azimuth_ref */
    int32_t hold_position;    /* non-zero: do not translate, only aim the camera */
    double  distance;         /* horizontal distance to subject, m (NaN = keep current) */
    double  height;           /* vehicle height above the subject's feet, m (NaN = keep current) */
    double  azimuth;          /* rad (NaN = keep current) */
    double  distance_rate;    /* m/s */
    double  height_rate;      /* m/s */
    double  azimuth_rate;     /* rad/s */
    double  duration;         /* s; rates apply for this long, then the station holds. 0 = rates apply forever */
    double  frame_x, frame_y; /* where the subject's centre should sit in the image, tangent coordinates */
} dr_shot;

/* Safety envelope.  The planner never commands a state outside it. */
typedef struct {
    double min_distance;          /* keep-out radius around the subject, m (never fly over the person) */
    double max_distance;          /* m */
    double min_height;            /* above the subject's feet, m */
    double max_height;            /* above the subject's feet, m */
    double max_alt_above_home;    /* hard ceiling, m (legal limit minus margin) */
    double max_radius_from_home;  /* geofence radius, m */
    double max_speed_xy;          /* m/s */
    double max_speed_up;          /* m/s */
    double max_speed_down;        /* m/s */
    double max_accel;             /* m/s^2, commanded-velocity slew limit */
    double max_yaw_rate;          /* rad/s */
    double cam_elevation_min;     /* rad, most downward tilt the cradle allows */
    double cam_elevation_max;     /* rad */
    double max_cam_rate;          /* rad/s */
} dr_limits;

/* Tunables with defaults from dr_default_config(). */
typedef struct {
    double subject_height;        /* m, standing height of the person */
    double subject_accel_sigma;   /* m/s^2, process noise of the walking/running model */
    double bearing_sigma;         /* rad, 1-sigma of box-centre direction */
    double size_sigma_rel;        /* relative 1-sigma of apparent height (0.08 = 8 %) */
    double gate_sigma;            /* association gate, in sigmas */
    double coast_time;            /* s without detections before SEARCHING */
    double lost_time;             /* s without detections before LOST */
    double pos_gain;              /* 1/s, station position error -> velocity */
    double vel_feedforward;       /* 0..1, fraction of subject velocity fed forward */
    double yaw_gain;              /* 1/s */
    double cam_gain;              /* 1/s */
    double course_min_speed;      /* m/s, below this the subject's course is frozen */
    dr_limits limits;
} dr_config;

/* ---------------------------------------------------------------- outputs */

typedef enum {
    DR_TRACK_IDLE      = 0,  /* no subject locked */
    DR_TRACK_TRACKING  = 1,
    DR_TRACK_COASTING  = 2,  /* brief dropout, flying on prediction */
    DR_TRACK_SEARCHING = 3,  /* stopped, sweeping yaw/tilt around last bearing */
    DR_TRACK_LOST      = 4   /* stopped; caller should alert the pilot and land or return */
} dr_track_status;

enum {  /* bits of dr_command.limit_flags: which limits are shaping the command */
    DR_LIM_MIN_DISTANCE = 1 << 0,
    DR_LIM_MAX_DISTANCE = 1 << 1,
    DR_LIM_HEIGHT       = 1 << 2,
    DR_LIM_CEILING      = 1 << 3,
    DR_LIM_GEOFENCE     = 1 << 4,
    DR_LIM_SPEED        = 1 << 5,
    DR_LIM_ACCEL        = 1 << 6,
    DR_LIM_YAW_RATE     = 1 << 7,
    DR_LIM_CAM_RANGE    = 1 << 8
};

typedef struct {
    double  t;
    int32_t status;           /* dr_track_status */
    dr_vec3 pos;              /* subject feet, NED m */
    dr_vec3 vel;              /* NED m/s */
    double  pos_sigma;        /* 1-sigma horizontal position uncertainty, m */
    double  range;            /* slant range camera -> subject centre, m */
    double  course;           /* subject direction of travel, rad from north */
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
    /* Predicted subject centre in the image if the command is followed (for the UI overlay). */
    double   pred_xn, pred_yn;
} dr_command;

/* ------------------------------------------------------------------- API */

typedef struct dr_core dr_core;

uint32_t   dr_abi_version(void);
dr_config  dr_default_config(void);

dr_core   *dr_core_create(const dr_config *cfg);
void       dr_core_destroy(dr_core *c);
void       dr_core_set_config(dr_core *c, const dr_config *cfg);

/* Feed sensors.  Calls may arrive in any interleaving; each carries its own time. */
void       dr_core_set_vehicle(dr_core *c, const dr_vehicle_state *s);
void       dr_core_set_camera(dr_core *c, const dr_camera_attitude *a);

/* Lock onto detections[index] as the subject (index -1 = release the lock). */
int32_t    dr_core_lock(dr_core *c, double t_frame, const dr_detection *detections, int32_t count, int32_t index);

/* Per video frame: all person detections in that frame, captured at t_frame.
 * Returns the index associated with the subject, or -1 if none passed the gate. */
int32_t    dr_core_frame(dr_core *c, double t_frame, const dr_detection *detections, int32_t count);

/* Select the shot.  Rates and duration start counting at t. */
void       dr_core_set_shot(dr_core *c, double t, const dr_shot *shot);

/* Run at a fixed rate (20 Hz nominal).  Never blocks. */
dr_command dr_core_step(dr_core *c, double t);
dr_subject dr_core_subject(const dr_core *c);

#ifdef __cplusplus
}
#endif
#endif /* DRAGON_CORE_H */
