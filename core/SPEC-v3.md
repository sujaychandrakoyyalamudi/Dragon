# DragonCore ABI v3 — obstacles, come back to me, flight plans

Specification by the project lead for the step after ABI v2 (tracker, shot
planner, safety envelope). It adds a "mission layer" on top. Nothing in v2
changes meaning; all new behaviour is off until the new calls are used
(no obstacles fed = no obstacle shaping; mode stays DR_MODE_SHOT).

Where this file and `include/dragon_core.h` disagree after v3 is implemented,
the header wins; deviations and their reasons are listed in `REVIEW.md`.

## 1. New API (append to dragon_core.h, bump DR_CORE_ABI_VERSION to 3)

```c
/* ------------------------------------------------------------- obstacles */

typedef enum {
    DR_FRAME_NED    = 0,   /* world, same datum as dr_vehicle_state.pos */
    DR_FRAME_BODY   = 1,   /* x forward, y right, z down, origin at the vehicle centre */
    DR_FRAME_CAMERA = 2    /* x right, y down, z along the optical axis, origin at the lens */
} dr_frame;

typedef struct {
    dr_vec3 pos;           /* m, in the frame given to dr_core_obstacles() */
    double  radius;        /* m, half-width of what this point stands for (beam footprint); 0 = use cfg.obstacle_radius */
} dr_obstacle;

enum { DR_OBS_SOURCES = 4 };   /* 0 = proximity ring, 1 = forward depth, 2 = rear depth, 3 = 360-degree planar scanner */

/* Give the core everything one sensor saw at time t (replaces nothing: points are
 * merged into the obstacle memory and expire cfg.obstacle_memory seconds after
 * they were last seen).  count = 0 is valid and means "this sensor saw nothing",
 * which also tells the core the sensor is alive. Points nearer than
 * cfg.obstacle_self_radius to the vehicle centre and points inside the subject's
 * cylinder are ignored (the person is not an obstacle; keep-out handles them). */
void dr_core_obstacles(dr_core *core, int32_t source, int32_t frame, double t,
                       const dr_obstacle *points, int32_t count);

/* ------------------------------------------------------------------ modes */

typedef enum {
    DR_MODE_SHOT   = 0,    /* fly the current dr_shot (v2 behaviour) */
    DR_MODE_PLAN   = 1,    /* run the flight plan */
    DR_MODE_RETURN = 2,    /* come back to the person */
    DR_MODE_HOLD   = 3     /* stop and hold position; camera keeps tracking */
} dr_mode;

void dr_core_set_mode(dr_core *core, int32_t mode);

/* ------------------------------------------------------------ flight plan */

typedef enum {
    DR_ITEM_SHOT   = 0,    /* subject-relative shot */
    DR_ITEM_PATH   = 1,    /* fly through way-points */
    DR_ITEM_WAIT   = 2,    /* hold the present station */
    DR_ITEM_RETURN = 3     /* come back to the person; the plan ends when arrived */
} dr_item_kind;

typedef enum {
    DR_AIM_SUBJECT = 0,    /* camera on the person (coasts on the last estimate when not tracked) */
    DR_AIM_POINT   = 1,    /* camera on aim_point */
    DR_AIM_AHEAD   = 2     /* camera along the direction of travel, level */
} dr_aim;

typedef enum {
    DR_PATH_WORLD   = 0,   /* way-points are NED positions (same datum as the vehicle) */
    DR_PATH_SUBJECT = 1    /* way-points are offsets from the subject's position when the item starts
                              (x north, y east, z = NED: negative is above the subject's feet) */
} dr_path_frame;

typedef struct {
    int32_t kind;          /* dr_item_kind */
    int32_t tag;           /* app-defined (e.g. 1 = record video, 2 = take photos); reported while the item runs */
    dr_shot shot;          /* DR_ITEM_SHOT */
    double  duration;      /* s. SHOT/WAIT: time in the item; 0 = SHOT uses shot.duration, and if that is 0 too
                              the item lasts until dr_core_plan_next(). PATH: ignored. */
    int32_t path_first;    /* DR_ITEM_PATH: index of the first way-point in the path array */
    int32_t path_count;    /* number of way-points (>= 1) */
    int32_t path_frame;    /* dr_path_frame */
    double  speed;         /* m/s along the path (clamped by limits) */
    int32_t aim;           /* dr_aim */
    dr_vec3 aim_point;     /* NED, for DR_AIM_POINT */
} dr_plan_item;

enum { DR_PLAN_MAX_ITEMS = 64, DR_PLAN_MAX_POINTS = 512 };

/* Copy a plan in. Returns 0 on success, a negative code if it is malformed
 * (too long, bad indices, non-finite numbers); a rejected plan leaves the old one in place. */
int32_t dr_core_set_plan(dr_core *core, const dr_plan_item *items, int32_t item_count,
                         const dr_vec3 *path, int32_t point_count);
void dr_core_plan_start(dr_core *core, double t);   /* DR_MODE_PLAN from item 0 */
void dr_core_plan_next(dr_core *core);              /* skip to the next item */

typedef struct {
    int32_t mode;          /* dr_mode now in force */
    int32_t item;          /* running plan item, -1 when no plan runs */
    int32_t tag;           /* that item's tag */
    double  item_elapsed;  /* s */
    double  item_progress; /* 0..1 (time for SHOT/WAIT, distance for PATH) */
    int32_t return_phase;  /* dr_return_phase */
    double  return_eta;    /* s, estimated time to get back to the person from here; NaN = unknown */
    int32_t home_valid;    /* non-zero when home_point may be sent to the flight controller */
    dr_vec3 home_point;    /* NED: where the flight controller should return to on its own if the phone dies:
                              cfg.return_distance from the person, on the vehicle's side */
    int32_t obstacle_count;/* points now in the obstacle memory */
    double  nearest_obstacle; /* m from the vehicle centre; NaN = none in memory */
} dr_mission_status;

void dr_core_mission(const dr_core *core, dr_mission_status *out);

typedef enum {
    DR_RET_IDLE     = 0,
    DR_RET_DIRECT   = 1,   /* person in view: fly to them */
    DR_RET_TRAIL    = 2,   /* person hidden: fly to where they were last seen, along the way they walked */
    DR_RET_SEARCH   = 3,   /* at the last known place: turn and look */
    DR_RET_ARRIVED  = 4,   /* holding cfg.return_distance from the person at cfg.return_height: the app may land */
    DR_RET_FAILED   = 5    /* could not find the person: the app falls back to the flight controller's own return */
} dr_return_phase;
```

Additions to existing structs (append at the end, defaults in dr_default_config):

```c
/* dr_limits: max_tilt exists since v2; v3 adds the behaviour of section 2.6 */

/* dr_config */
    double vehicle_radius;        /* m, centre to prop tip + margin */
    double obstacle_margin;       /* m, clearance kept between the vehicle's radius and any obstacle point */
    double obstacle_radius;       /* m, default half-width of an obstacle point */
    double obstacle_self_radius;  /* m, ignore points closer than this (own airframe) */
    double obstacle_memory;       /* s a point is remembered after it was last seen */
    double obstacle_brake;        /* m/s^2 braking for an obstacle, after obstacle_react; measured (2.2) */
    double obstacle_ground;       /* m, points lower than this above the ground under the vehicle are ground, not obstacles */
    double sense_range;           /* m, how far the all-round ring reaches; caps speed (2.2). 0 = no cap ("open field" mode) */
    double depth_range;           /* m, reach of the forward depth sensor along the camera axis (source 1); 0 = none */
    double depth_half_fov;        /* rad, half field of view of that sensor */
    double scan_range;            /* m, reach of the 360-degree planar scanner (source 3); 0 = none. Added after step 0. */
    double obstacle_react;        /* s from the first sight of an obstacle until the vehicle brakes. Added after step 0; last field. */
    double return_distance;       /* m from the person where "come back" ends (>= 1.15 * min_distance) */
    double return_height;         /* m above the person's feet at the end of a return */
    double return_speed;          /* m/s */
    double search_time;           /* s to look around before giving up */
    double stuck_time;            /* s without progress before trying the next way round */

/* dr_command */
    int32_t mode;                 /* dr_mode in force */
    int32_t events;               /* DR_EVT_* raised by this step (one step only) */

enum {
    DR_EVT_ITEM_CHANGED  = 1 << 0,
    DR_EVT_PLAN_DONE     = 1 << 1,
    DR_EVT_ARRIVED       = 1 << 2,
    DR_EVT_RETURN_FAILED = 1 << 3,
    DR_EVT_BLOCKED       = 1 << 4,   /* no way round found; holding */
    DR_EVT_WIND_LIMIT    = 1 << 5
};
/* new limit flags */
    DR_LIM_OBSTACLE = 1 << 10,
    DR_LIM_TILT     = 1 << 11
```

## 2. Behaviour

### 2.1 Obstacle memory
- Points arrive in NED, body or camera frame with a timestamp; the core turns
  them into NED with the vehicle/camera state interpolated at that time (it
  already keeps 2 s of history).
- Store in a hashed voxel set, 0.5 m cells, bounded (at most 2048 cells; when
  full, drop the oldest). A cell remembers when it was last seen and the
  largest radius reported. Cells expire after `obstacle_memory`.
- A source that reported "nothing" clears nothing by itself (no free-space
  carving in v3); expiry does the forgetting.
- Ground is not an obstacle: with a known agl, drop points less than
  `obstacle_ground` above the ground under the vehicle (flat-ground assumption
  over the few metres the sensors reach); with agl unknown, drop points more
  than 25 degrees below the horizon as seen from the vehicle. The v2 `min_agl`
  barrier looks after the ground.
- dr_abi_struct_size(): 9 = dr_obstacle, 10 = dr_plan_item, 11 = dr_mission_status.

### 2.2 Safety filter (always on when the memory is not empty)
After the planner has produced a velocity, for every remembered cell within
reach: with d = distance from the vehicle centre to the cell minus
(vehicle_radius + cell radius + obstacle_margin) and n = unit vector toward it,

    v . n  <=  stop(d)                                   if d >= 0
    v . n  <=  -0.5 m/s * min(1, -d / 0.5)               if d < 0   (back out)

where stop(D) is the speed from which the vehicle stops within D metres:

    distance to stop:  d(v) = v * t + v^2 / (2 * a)      a = obstacle_brake, t = obstacle_react
    stop(D) = 0                                          if D <= 0
    stop(D) = -a * t + sqrt(a^2 * t^2 + 2 * a * D)       else

This is the one stopping law of the core for obstacles: the filter, the speed cap below and
every other place that has to know when to brake for an obstacle use it. The numbers were
measured in SITL with the real settings (distance flown after an obstacle first appears):
Dragon-S a = 1.9 m/s^2, t = 0.25 s; Dragon-L a = 4.0 m/s^2, t = 0.65 s. The filter may be
slower than stop(d) for damping, never faster.

Apply by repeated projection (a few passes) so the vehicle slides along
surfaces; never increases speed. Sets DR_LIM_OBSTACLE. The accel limiter runs
before this filter and must not undo it (obstacle and keep-out limits outrank
acceleration limits, as in v2).
Additionally, when sense_range > 0, cap the speed in every horizontal direction u to
stop(reach(u) - vehicle_radius - obstacle_margin), where
reach(u) = depth_range if source 1 reported within the last 0.5 s and u lies within
depth_half_fov of the camera axis, else sense_range if source 0 reported within the
last 0.5 s, else 0: you cannot out-fly what you can see.
Where the cap is 0 because nothing can be seen far enough, the core does not creep forward
blind: it holds and sets DR_LIM_OBSTACLE, so that the app can say why. (Holding is not being
stuck: it raises no DR_EVT_BLOCKED, starts no climb and skips no way-point.)
With sense_range = 0 the user has declared open space: no cap, but remembered
obstacles still shape the command.
Addition (scanner): reach(u) is the largest reach among the alive sources that cover u;
the planar scanner (source 3, scan_range) covers every horizontal direction. Its plane is
fixed to the body: it sees vertical things (trunks, walls, poles, people), not overhangs,
branches or wires at flight level, and it meets the ground ahead when the nose is down
(ground rejection applies to its points as to all others).

### 2.3 Finding a way round (local planner)
Used whenever the straight line from the vehicle to its current goal point
(station, way-point or return goal) is blocked by remembered cells inflated by
vehicle_radius + margin, at the vehicle's height band (cells within +-1 m in z):
- 2-D grid A* in the horizontal plane, 0.5 m cells, 24 m x 24 m window centred
  on the vehicle, 8-connected, unknown space is free, goal clamped to the
  window edge. Re-plan at 2 Hz or when a new obstacle blocks the current path.
  Follow the path with a look-ahead point; the safety filter still applies.
- If A* finds no path, or progress toward the goal is less than 0.5 m in
  `stuck_time`: try going over — climb in 1.5 m steps (only while nothing is
  remembered above within 2 m, and below max height / ceiling), re-plan at each
  step. If that fails too: hold, raise DR_EVT_BLOCKED.
- Keep-out around the person, ceiling, geofence and ground clearance apply to
  every path (treat the keep-out cylinder as blocked cells).

### 2.4 Come back to me (DR_MODE_RETURN)
- Trail: while the person is TRACKING, append their position to a trail
  (1 m spacing, 512 points, oldest dropped).
- DIRECT (person TRACKING or COASTING): goal = point `return_distance` from the
  person toward the vehicle, at `return_height` above their feet; speed
  `return_speed`; uses 2.3 for obstacles. When within 0.5 m of the goal and
  slower than 0.3 m/s for 1 s: ARRIVED (+ DR_EVT_ARRIVED). Keeps station there
  (the person may walk; the goal follows) until the mode changes.
- TRAIL (person SEARCHING or LOST when the return starts, or lost on the way):
  fly to the trail point nearest to the vehicle, then along the trail to its
  end, 2.5 m above the trail (clamped by limits), camera looking along the
  trail. If the person is seen again: DIRECT.
- SEARCH: at the end of the trail, turn slowly through 360 degrees (camera
  level, then 20 degrees down) for `search_time`. Seen: DIRECT. Otherwise
  FAILED (+ DR_EVT_RETURN_FAILED) and hold.
- `home_point` in dr_mission_status is the DIRECT goal when the track is good
  (pos_sigma small), frozen otherwise.
- `return_eta` = path length to the goal / return_speed + descent time.

### 2.5 Flight plan (DR_MODE_PLAN)
- Items run in order. SHOT: as dr_core_set_shot + timer. WAIT: hold the station.
  PATH: fly the polyline at `speed` with a look-ahead follower, slowing for
  corners so lateral acceleration stays within max_accel and stopping at the
  last point; way-points are a hard promise only where limits allow (a
  way-point inside the keep-out cylinder or above the ceiling is approached as
  closely as the limits permit, then skipped). RETURN: 2.4, plan ends at ARRIVED.
- Losing the person: SHOT items pause as in v2 and, if the person stays LOST
  for `lost_time`, the plan aborts into DR_MODE_RETURN (TRAIL). PATH items with
  DR_AIM_SUBJECT keep flying (camera coasts). PATH with a SUBJECT frame needs
  the person TRACKING at item start, else the plan aborts into RETURN.
- End of plan: DR_EVT_PLAN_DONE, mode becomes DR_MODE_HOLD.

### 2.6 Wind limit
Vehicle tilt = acos(cos(roll) * cos(pitch)). If tilt > 0.85 * max_tilt for 1 s:
multiply the horizontal speed limit by 0.8 (not below 1 m/s), set DR_LIM_TILT,
raise DR_EVT_WIND_LIMIT once; recover by 10 % per second when tilt < 0.6 * max_tilt.

## 3. Tests to add (closed-loop simulator)
World: flat ground plus vertical cylinders (trees, poles) and boxes (walls,
buildings) with line-of-sight occlusion of the person. Sensors: proximity ring
(6 sectors of 60 x 60 degrees, 8x8 zones each, 3.5 m range, 10 Hz, noise,
drop-outs) and a forward depth sensor (camera field of view, 5 m, 10 Hz).
Scenarios, each with pass/fail numbers:
1. Follow past a row of trees (person walks between them): no clearance
   violation (>= vehicle_radius + 0.3 m from any obstacle), person kept in frame.
2. Head-on wall while backing away in a "lead" shot: stops, min clearance kept.
3. Pillar between drone and person during RETURN: goes round, arrives.
4. Building corner: person walks round a corner and is lost; RETURN follows the
   trail and re-acquires.
5. U-shaped trap toward the goal: escapes by path memory or climbs over; if not
   possible, BLOCKED is raised and the vehicle holds with clearance.
6. Hedge/wall lower than the ceiling between drone and goal: climbs over.
7. Flight plan: dronie -> orbit -> world path of 5 way-points -> return; all
   items complete in order, events raised once each, limits never broken.
8. Plan with the person lost mid-shot: aborts into RETURN.
9. Wind limit: tilt held above threshold -> speed limit drops, event raised.
10. Property tests: with random obstacle fields and random goals the filter
    never commands a velocity that closes on a cell faster than the barrier
    allows, outputs are finite, and memory stays bounded.
