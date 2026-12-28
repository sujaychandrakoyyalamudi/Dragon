# DragonCore ABI v3 — obstacles, come back to me, flight plans

Specification by the project lead for the step after ABI v2 (tracker, shot
planner, limits). It adds a "mission layer" on top. Nothing in v2
changes meaning; all new behaviour is off until the new calls are used
(no obstacles fed = no obstacle shaping; mode stays DR_MODE_SHOT).

Section 1 is the interface as it was asked for; the header `include/dragon_core.h` wins
where they differ. Section 2 describes the behaviour as built, with the reasons where it
differs from the first version of this specification. Results: `README.md`.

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
/* dr_limits: max_tilt exists since v2; v3 adds the behaviour of section 2.8 */

/* dr_config */
    double vehicle_radius;        /* m, centre to prop tip + margin */
    double obstacle_margin;       /* m, clearance kept between the vehicle's radius and any obstacle point */
    double obstacle_radius;       /* m, default half-width of an obstacle point */
    double obstacle_self_radius;  /* m, ignore points closer than this (own airframe) */
    double obstacle_memory;       /* s a point is remembered after it was last seen */
    double obstacle_brake;        /* m/s^2 braking for an obstacle, after obstacle_react; measured (2.2) */
    double obstacle_ground;       /* m, points lower than this above the ground under the vehicle are ground, not obstacles */
    double sense_range;           /* m, reach of the all-round ring (source 0); 0 = not fitted (default) */
    double depth_range;           /* m, reach of the forward depth sensor along the camera axis (source 1); 0 = none */
    double depth_half_fov;        /* rad, half field of view of that sensor */
    double scan_range;            /* m, reach of the 360-degree planar scanner (source 3); 0 = none. Added after step 0. */
    double obstacle_react;        /* s from the first sight of an obstacle until the vehicle brakes. Added after step 0. */
    int32_t careful;              /* non-zero (default): fly only as fast as the sensors see (2.3). 0 = "open field". Added last, with the next three. */
    double careful_ceiling;       /* m above the person's feet that the owner has released (2.4) */
    double scan_height;           /* m, scan plane above the vehicle's lowest point */
    double scan_lean;             /* rad by which the beam may leave that plane */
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
    DR_EVT_WIND_LIMIT    = 1 << 5,
    DR_EVT_RANGEFINDER   = 1 << 6    /* the height above ground does not follow the vehicle when that rises or sinks (2.4) */
};
/* new limit flags */
    DR_LIM_OBSTACLE        = 1 << 10,  /* an obstacle, or a horizontal speed limited by sight */
    DR_LIM_TILT            = 1 << 11,
    DR_LIM_CAREFUL_CEILING = 1 << 12,  /* only careful_ceiling keeps the vehicle from going higher; with HEIGHT or BLOCKED */
    DR_LIM_CAREFUL_SINK    = 1 << 13,  /* sinks more slowly than asked: only the rangefinder looks there */
    DR_LIM_NOD             = 1 << 14,  /* speeds up and slows down for a moment, so that the scanner sees the whole height of its way */
    DR_LIM_BYSTANDER       = 1 << 15   /* the person's circle, around somebody else (2.9) */
```

## 2. Behaviour, as built

R is the clearance `vehicle_radius + obstacle_margin`: 1.30 m for Dragon-S, 2.30 m for Dragon-L, from the
vehicle's centre. The flight controller stops at 1.0 and 2.0 m on its own.

### 2.1 Obstacle memory
- Points arrive in NED, body or camera frame with a timestamp and are placed with the vehicle's and the camera's
  state at that time.
- Hashed cells of 0.5 m, at most 2048; when full, the one that was not seen for the longest time goes. A cell keeps the
  nearest point of the newest scan. (The largest radius ever seen, as first specified, closes gaps for good.)
- A cell is forgotten `obstacle_memory` (15 s) after it was last seen; after 3 s if it was in view for less than 1 s,
  because that may be somebody walking by. In careful mode after 6.5 s: a nod shows the top of a hedge for less than 1 s, and the look that
  has shown it counts for 6 s (2.3). (With 3 s two of 30 flights came back into a hedge that they had seen, one of them touched it.) A new cell above or below a known one inherits its age: a wall along which
  the vehicle climbs is one thing.
- While the vehicle is above something that it flies over, the memory lasts 60 s: nothing on board sees what is
  steeply below. (With 15 s, Dragon-S had forgotten the fence when it came down behind it: 0.05 m.)
- A point that counts as ground refreshes what is remembered right next to it: otherwise the lower half of a fence among
  bushes was forgotten.
- A cell is dropped when rays pass through it again and again (each sight is worth 4 looks, at most 12). Things thinner
  than the beam do not lose trust that way.
- Ground is not an obstacle: with a known agl (one that is believed, see 2.4), points less than `obstacle_ground` above the ground are dropped, where the
  ground slopes evenly from under the vehicle to the person's feet; with agl unknown, points more than 25 degrees
  below the horizon. `min_agl` looks after the ground.
- The person is not an obstacle: points within 0.7 m of them, and as much more as their position is uncertain, at most 1 m, are dropped.
- dr_abi_struct_size(): 9 = dr_obstacle, 10 = dr_plan_item, 11 = dr_mission_status.

### 2.2 The limits (always on when the memory is not empty)
The vehicle keeps a cylinder free: R to all sides, up and down. A remembered cell is either beside it or above / below it.
For a cell beside it, with d = horizontal distance - R - cell radius and n = the direction towards it:

    v . n  <=  stop(d)                                   if d >= 0
    v . n  <=  -min(0.5 m/s, -d / 1 s)                   if d < 0   (back out)

where stop(D) is the speed from which the vehicle stops within D metres:

    distance to stop:  d(v) = v * t + v^2 / (2 * a)      a = obstacle_brake, t = obstacle_react
    stop(D) = 0                                          if D <= 0
    stop(D) = -a * t + sqrt(a^2 * t^2 + 2 * a * D)       else

This is the one stopping law of the core for obstacles; the filter may be slower for damping, never faster.
Dragon-S: a = 1.9 m/s^2, t = 0.55 s. Dragon-L: a = 4.0 m/s^2, t = 0.95 s. The flight controller itself needs 0.25 and 0.65 s
(measured in SITL). The rest is the age of a ring reading, measured on the Link board: 100 ms exposure, up to 59 ms until
the sensor is read, 45 ms over Bluetooth, up to 50 ms until the next step, 35 ms back.

All horizontal limits are applied together: the closest velocity that keeps them. If there is none, the least important
ones give way, as little as possible. The order: out of the inner 60 % of the margin around obstacles
(0.66 m for S, 1.22 m for L from the propellers); not getting closer to an obstacle; not into anybody else's circle, nor closer to them inside it (2.9); out of the person's circle; out of everybody else's; out of the rest of the margin; the geofence. The filter comes after the
acceleration limit and may override it. Sets DR_LIM_OBSTACLE. More than 60 limits at once are not solved: then the vehicle stops.

**How fast out of the way.** Two limits with a narrow angle between them can be kept only by flying fast along the gap: between two posts, or between a person and a wall, that was the top speed of the vehicle (before: 4 m/s for S and 12 m/s for L in open field, and 1 m/s in careful mode straight at
somebody inside their circle, because the speed that this person asked for was taken as the measure for the way out from between the posts). So each group of limits is kept with no more speed than the largest single request in it: 0.5 m/s for obstacles, their pace and 1 m/s for people. Only to get out of
the person's way past something else, or back over the geofence, it may be twice that. What such a speed cannot keep gives way, as little as the slowest way out needs.

**Drift.** The position wanders, so a vehicle that "stands" beside a wall moves towards it by some cm/s, and the wall that it remembers moves with it.
- As long as nothing is within the inner margin, no obstacle is approached faster than the stopping law allows. When something is, getting away from it comes first: what is deepest in the inner margin is never approached, and nothing else can
  become nearer than that. (Until v49 the vehicle was not allowed to get closer to any place within its whole margin first. In a corner every way out leads nearer to some place on one of the two walls, so it stood still there and the
  drift carried it into a wall: with a person 1 m away in 9 of 20 flights with Dragon-S and 3 of 20 with Dragon-L, scanner working.)
- The way out may lead towards somebody, also inside their circle: at 0.5 m/s at most, and no farther than to where nothing is within the inner margin any more. With people first the vehicle stood still in the corner again.
- Out of the inner margin it goes at up to 0.2 m/s also where no sensor looks: it was there before it drifted. (Until v30 the person's circle came
  first and nothing moved without sight: hovering between a wall and a person both drones touched the wall within half a minute in 9 of 10 flights.)
- Whoever comes nearer to an obstacle at less than 0.3 m/s can stop in front of it: that is no reason to go over it or under it. Nor are the parts of a wall
  above and below the level of a vehicle beside it. (Dragon-S took the wall for a roof and sank along it to 0.33 m above the ground.)
- When floor and ceiling leave no room the vehicle stays in the middle between them; it never goes down for anything but the legal height.
- What nothing sees any more cannot be held at a distance: with a failed scanner the gap to a wall is used up by the drift. See README, "When the scanner fails".

`dr_config.careful` decides what holds beyond this: 2.3 and 2.4 (default), or open field, where the owner declares the space
free. What is seen is avoided in both.

### 2.3 Careful: never faster than it can see

What the sensors reach, and so what the presets assume (the app passes the real values):

| | by day | dim light | sees |
|---|---|---|---|
| ring, source 0 (option) | 0.3 m | 0.8 m | all round; ST data sheet DS13865 Rev 8, page 22 |
| phone's depth, source 1 (1x lens only) | 4 m | 4 m | 25 degrees around the camera's axis, all heights |
| scanner, source 3 | 6 m | 10 m | all round, but one plane, fixed to the airframe |

The horizontal speed in a direction u is the largest of these; where all are 0 the vehicle holds, with DR_LIM_OBSTACLE:

1. Ring: `stop(sense_range - R)`. With 0.3 or 0.8 m that is 0: nothing that is planned rests on the ring.
2. Phone's depth: `stop(depth_range - R)` when the way, climb or descent included, is within `depth_half_fov` of the camera's axis.
3. Scanner: see below.
4. Scanner and depth together: the scanner sees from afar what reaches into its plane, the camera has to see only the rest, so
   it is `min(stop(scan_range - R), stop(depth_range - G))` with G = vehicle_radius + obstacle_margin / 2.
5. Flown space: where the vehicle has been in this flight nothing stood. The last 2048 places are kept (0.5 m apart, for Dragon-L 0.7 m).
   Along them it may do 2.0 m/s with the scanner reporting, 1.0 m/s without, as far as it can stop within them.

The scanner's plane lies `scan_height` above the vehicle's lowest point (0.22 m on both). A hedge that ends between the two never
enters it while the vehicle is level or leans back, as it does with the wind from behind: in the first version Dragon-L
touched hedges of its own height in 27 of 32 flights. A bough that hangs down to between the two is missed when it leans forward.
**The rule: the whole height of the way must have been looked at.** The planner keeps where the vehicle was and how the plane lay
in the last 6 s (60 glances), and from that knows how far ahead the plane has passed below the vehicle and how far above it. The scanner counts
only as far as both. `scan_lean` is taken off for the beam's own error.

In no steady attitude does the plane pass both below and above. So the vehicle **nods** when it has less than 3.5 m of looked-at way
left and nobody else sees it: for 1.5 s it holds back and pushes forward (or the other way round), with zero displacement in
the mean and at most 1.5 x `max_accel`. The look that takes more comes last. How well the vehicle follows is learnt from its attitude. The speed with nothing but
the scanner is therefore lower:

    nodding = 0.9 * min( stop(scan_range - R), stop'(scan_range - G) )      stop' = with 1.5 s more reaction time

The nod has an envelope: Dragon-S up to 5.8 degrees of nose-up lean and 12.7 of nose-down, Dragon-L 9.6 and 16.2. Where the wind asks for more
(from behind about 3 m/s for S, 6 to 7 m/s for L), the vehicle flies by the camera's depth or along its flown space, or it holds.

**Nods and height.** A look is worth nothing any more when the vehicle has sunk by 0.25 m, so while it nods it does not go down on the spot, only along the slope that the
scan plane covers or the depth camera sees. (It did both at first: on the way from high up to an orbit Dragon-L nodded in place for up to 32 s without getting on.)
Nearly above its place (a quarter of the station's distance from it when the person stands, 1.5 m from a way-point) it goes down first and does not nod.
When it has nodded for 4.5 s and made less than 2 m, because the wind is at the edge of what nods can do, it goes down for as long before it tries again.

**Closer first.** Where nothing sees the way to its place around the person but the camera looks along the way to the person, it goes closer first, down
along the line of sight, and from there to its place.

"Blind" (route.blind, the clock for giving up) counts only for a wish above 0.3 m/s, for a station only when the distance to the person has to change, and
not while the vehicle goes down.

The order matters: limits are applied to the wished velocity first, then the sensors look along what is left of it. (They
looked along the wish at first; at the edge of the area the vehicle then stood still although the way along the edge was free.)

When a limit pushes the vehicle, above all when the person walks at it, what reaches into the scan plane has to do, and half of the
margin may be used up: getting out of the way comes first.

Below 0.1 m/s the vehicle holds instead of creeping. Holding is not being stuck: no DR_EVT_BLOCKED, no climb, no way-point
skipped.

### 2.4 Careful: up and down

- **Up:** nothing on board looks up, so the vehicle climbs at its usual speed to `careful_ceiling` above the person's feet and no higher,
  with DR_LIM_HEIGHT and DR_LIM_CAREFUL_CEILING, until the owner releases more. Rates of a shot that lead beyond it stop
  there, the rest of the move goes on; a move that comes down again does. Ways over an obstacle stay below it too; when no other
  way is left DR_EVT_BLOCKED comes together with the flag. `max_height`, `max_alt_above_home` and the fence hold as well.
- Default 3 m (S) and 5 m (L): the owner has to look up that far for the take-off anyway (2.5 and 5 m), and Dragon-L's usual
  heights are 4 to 6 m. A lower take-off of Dragon-L would bring it nearer to people. The app must not take off higher than the
  ceiling.
- **Everything has a ceiling.** Shots, way-points, returns and ways over an obstacle all stay below `max_height`, `careful_ceiling` and `max_alt_above_home`, and a climb slows down so that it ends there. (Way-points did not know `max_height`: with 8 m
  allowed they were flown at 20 to 30 m; and after a change of the task only `max_accel_z` stopped a climb, up to 2.6 m too high.) `max_alt_above_home` comes before everything else. What is below lifts the vehicle above the released
  ceiling by at most 0.7 x `min_agl`: enough for a hedge or a car below it.
- **No way-point is flown lower** than `min_height` and `min_agl` above the ground below the vehicle or, where nothing shows that, above the person's feet, or above home when nobody is known.
- **A rangefinder that is wrong.** 0.05 m or less is no reading. What really lies below gets farther away as the vehicle rises: a reading that does not do that over 0.5 m of climb or descent is not used until it does again, and DR_EVT_RANGEFINDER is raised
  once. On a flat way (more than 0.8 m sideways for each metre up or down) the ground may rise as well: there only a reading that has jumped is doubted, after 1 m. After a jump a reading counts as the ground only within 0.5 m of where the ground was, or at the
  person's feet, or once it has changed by itself by 0.45 m, which shows that it is alive. One that freezes without a jump may lift the ceiling by 2 m at most. (Before, a reading of 0 made every scanner point "ground": both drones flew into a wall at 3 m/s, and with a person in view they climbed without end.)
- **What the heights count from.** Ceiling, `max_height`, the heights of shots, of the return and of way-points count from the ground at the person's feet; way-points and ways over an
  obstacle from the ground below the vehicle where that is higher. The estimate of the feet is not used for this as it is: the ground at their feet follows it by at most
  0.5 m per metre that they walk. While they stand it follows with 0.3 m/s, but not upwards when they are seen from steeper than 60 degrees and not at all from steeper than 70 degrees: from there the height
  of the feet is a guess. (In the first 3 s after a lock it follows at once: before that there is no good estimate.) From 20 m away on it counts 1.5 cm lower for every metre more, which is 0.9 degrees of error of the camera. Within 0.8 m of the point below, what the rangefinder
  sees may be their head and is not the ground. (Before, the ceiling hung on the estimate: with somebody right below a Dragon-L that had walls on three sides it climbed from 10 to
  20 m with 15 m released; in this folder's simulation 12 to 16 m beyond it in 3 of 5 flights. With 70 degrees as the limit upwards too, Dragon-L still got 1.3 to 2.6 m above it in 3 of 20 winds, between a
  wall and a person and with a failed scanner.)
- **Down:** on the spot 0.5 m/s, because only the rangefinder looks there. On the way, no steeper than the scan plane sees what the vehicle
  would pass over with less than 0.5 m to spare, at most 0.3 m per m. Where the camera's depth or the flown space cover the way down, as fast as those allow. With a person who walks downhill the
  vehicle goes down as well. Sets DR_LIM_CAREFUL_SINK.
- **Never down on to the person**, in careful mode or not: while they are within `min_distance` (with the same allowance for the error of their place as the circle has) the vehicle stays as high as it is (DR_LIM_MIN_DISTANCE). When somebody
  walks at it and a wall behind it, or what it cannot see there, keeps it from getting out of the way, it stands still. Without this rule it went on down to the height of its
  shot: with a failed scanner Dragon-S came down to 1.4 m above the ground, 1 m from the person. The limit binds only what this core commands: a landing is the
  flight controller's, and during it `guided` is 0 and the core sends nothing.
- **The edge of a car, a hedge or a roof is no slope.** The vehicle climbs with the ground that rises below it, at most as fast as it flies over it (45 degrees). (The step in the
  rangefinder's height counted as a slope of any steepness: wavering over the edge of a car Dragon-S climbed from 2.7 to 10.6 m, Dragon-L from 4.8 to 18.8 m.)

**Somebody right below** (`tracker.cpp`, `Planner::aim`). Within 20 degrees of the vertical the bearing to a person means nothing, and the box around them says nothing about the distance.
- The yaw stands still from 20 degrees on, and turns again when they are more than 25 degrees off. When they drop out of the picture for 0.5 s the vehicle turns round at 60 degrees per second,
  all the way if it has to, until it sees them. (Before, it followed the bearing: up to 3,925 degrees in 45 s.)
- From 60 degrees below the horizon the height of the box counts for distance only where at least 70 % of it is the length of the body, from 70 degrees not at all. The feet stay at the height they had, and are
  drawn to the ground that the rangefinder sees: slowly (as much news as one reading every 3 m of their walk, or every 30 s), not harder for a roof or a hedge than for a slope, and never upwards when they are within 0.8 m of the point
  below, because then it may see their head. (Before, a picture that cuts them off pushed the feet deeper and deeper: 8 m in 45 s, 21 m in one of the app's flights.)
- **Somebody who stands beside it.** The vehicle's own position wanders by some centimetres per second. A vehicle that keeps its place beside somebody who stands then thinks that it moves while their
  bearing stays the same, which looks like a great distance. So the bearing of somebody who stands (slower than 0.5 m/s) does not change their distance while the vehicle itself moves slower than
  0.5 m/s. (Before, Dragon-S took somebody 1 to 2 m beside it for up to 1.5 times as far away, outside its circle, and came down beside them by up to 1.4 m: in 5 of 20 flights between a wall and a
  person, and in none of the usual five.)

### 2.5 Finding a way round
Used whenever the straight line to the goal (station, way-point, return) is blocked at the vehicle's height.
- Twice a second, or when something new blocks the way: shortest ways to the goal from all of 48 x 48 nodes around the
  vehicle, unknown space is free. The vehicle flies towards the farthest node on its way that it can reach in a straight line. (Not A*:
  one path at a time jumps between two ways that are equally long; from all nodes the vehicle always goes on from where it is.)
- A plan holds for one goal. When the return goes on to another one (from the station to where the person was last) there is a new plan at once,
  and that the vehicle was as near to the old goal as it gets says nothing about the new one. (Before, a pillar that hid the person near the end
  of the way back ended it: the drone looked round for half a minute and gave up in 26 of 486 flights of a unit test, with the person right behind the pillar.)
- Nodes are 0.5 m apart (S, window +-12 m) or R / 2.6 = 0.88 m (L, +-21 m). With 0.5 m a dead end of Dragon-L's size did not
  fit into the window, whose edge counts as a way out.
- Ways keep R + 0.1 m. Only when there is none, R - 0.25 m is tried. The last metre beside a wall counts up to double.
- A goal outside the area that is set for the vehicle is replaced by the nearest place 0.5 m inside it. (The window ends at the edge, so
  that one remembered point near the straight way was enough for DR_EVT_BLOCKED.)
- A goal that is too close to something: the nearest free places do, within R + 1 m, for a shot within R + half its
  distance, for the trail within R + 3.5 m. A wall behind the station shortens the shot; a trunk does not.
- A way that turned out to be closed is left for another one, three times a minute at most, each with its own `stuck_time`. Then,
  or when there is no way: over it, in steps of 1.5 m while nothing is remembered above, below ceiling and maximum height.
  When it is the person who leaves no room to pass, the vehicle waits instead of flying over them.
- It comes down again where the rest of the way is free at the height of the goal, or right above the goal as far as the filter
  lets it.
- No way at all: hold, DR_EVT_BLOCKED once; new attempts after 5 s, 10 s, 20 s ... 60 s.

### 2.6 Come back to me (DR_MODE_RETURN)
- Trail: while the person is TRACKING, their position is noted every metre, 512 points, the oldest goes.
- DIRECT (person in view): to the point `return_distance` from the person on the vehicle's side, with `return_speed`. It
  stays as high as it is until the end is near, then sinks to `return_height`: people are easier to see from above and
  obstacles are fewer. ARRIVED: within 0.5 m or 12 % of the distance, whichever is more, and slower than 0.5 m/s, averaged, for 1 s; also
  when the place is taken and it is as near as it gets, or right above it when something below is in the way. Then it stays with
  the person. return_distance is 5 m (S) and 9 m (L), return_height 2 and 4 m.
- TRAIL (person SEARCHING or LOST): to the nearest point of the trail and along it to its end, half a keep-out radius above
  the person's height, camera ahead. Seen again: DIRECT. A person who comes in and out of view behind something does not
  make the search for a way round start again.
- **Along its own way:** once a second the direct way, at the speed that the sensors allow in this wind, is compared with the flown space, both with the time to come down
  (0.5 m/s) and, from high above, with the detour to where the camera can look down at the person. When its own way takes less than 90 % of the time and 2 s less, the vehicle goes back
  the way it came (phase TRAIL) as far as that pays, and on directly from there. If something stands in it now, or when it has been at its end, it is not tried again
  for 30 s; held on the direct way for 1.5 s, the vehicle takes its own. It leaves its own way only at places that it knew before the return began, and does not go twice to a place in front of a dead end. (It ran back and forth between the
  end of the dead end and its own way, up to 131 s; now 91 s at most.) Each new start has to be 2 s nearer to the end than the last one, so that it cannot go back and forth for ever
  (Dragon-L did, 33 m up in strong wind). 4,000 random returns from up to 40 m up and 60 m away, in winds that lean the vehicle by up to 18 degrees, with and
  without the camera's depth: all arrived, after 20 to 27 s on average and 78 s at most.
- Where nothing but the camera's depth could see the way round something, or the trail, the camera looks there instead of at the person.
- SEARCH: two full turns within `search_time`, the first looking far, the second near, beginning on the side to which the person was
  going. Seen: DIRECT. Otherwise FAILED (+ DR_EVT_RETURN_FAILED) and hold.
- `home_point` lies `return_distance` from the person on the vehicle's side (at least 5 m, rule P9 of
  `ardupilot/README.md`). It stays as it was when the track is poor or something stands there.
- `return_eta` = the shorter of the direct way (straight, round an obstacle, or along the trail) at the speed that the sensors allow, and its own way, plus the time for the
  height. It can be 40 % short when the wind changes or something is in the way.
- 10 s without any sight on the direct way: FAILED (+ DR_EVT_RETURN_FAILED), unless it is near enough (within 0.6 x return_distance of its place): ARRIVED.

### 2.7 Flight plan (DR_MODE_PLAN)
- Items run in order. SHOT: as dr_core_set_shot + timer. WAIT: hold the station. PATH: fly the polyline, slower before
  corners, stop at the last point. RETURN: 2.6, the plan ends at ARRIVED.
- Way-points inside the person's circle, above the ceiling, outside the fence or too low are replaced by the nearest place
  that is allowed. One that cannot be reached is passed over: after 3 s without getting closer, 8 s without any way. So is one above which somebody stands, from 1.5 x `min_distance` on.
- A shot goes on while the person is SEARCHING, around the place where they should be. LOST: the plan ends in DR_MODE_RETURN.
  PATH items keep flying. PATH with a SUBJECT frame needs the person TRACKING at its start, else RETURN.
- Careful: way-points above the ceiling are flown at the ceiling. 3 s without the scanner, or 15 s of holding because nothing sees the way
  (then with DR_EVT_BLOCKED), end the plan in DR_MODE_RETURN. After 1.5 s of holding the camera looks along the way, if its depth is fed. It then
  stays within 12 degrees of the direction of flight until the corner is passed.
- End of plan: DR_EVT_PLAN_DONE, then DR_MODE_HOLD. A new plan stops the one that runs.

### 2.8 Wind limit
Vehicle tilt = acos(cos(roll) * cos(pitch)). If tilt > 0.85 * max_tilt for 1 s: horizontal speed limit times 0.8 (not
below 1 m/s), DR_LIM_TILT, DR_EVT_WIND_LIMIT once; back by 10 % per second when tilt < 0.6 * max_tilt.

### 2.9 Who is the person, and everybody else (`tracker.cpp`)
- **In the picture.** Up to 12 other people get tracks of their own, also while nobody is locked or the subject is lost. When there are more, those nearest to the vehicle keep them, whether they are in the picture or were just in it. The cheapest pairs of tracks and boxes are found first, then two of them exchange their boxes where that is cheaper.
- **After more than 0.5 s out of sight** the subject is not looked for at a place in the picture but in metres. The `appearance` score decides: from 0.6 on anybody within the reach of a walk since then; below 0.4 nobody; in between, or unknown, only within 5 m
  of the way on which the subject was (its last place and up to 5 s of its walk). After `coast_time` it takes three pictures in a row, for a score in between half a second of comparisons, and nobody else in the picture who comes into question. (Before,
  a prediction up to 87 degrees off the axis was matched in the picture: a stranger 9 to 21 m away was taken in 16 of 20 flights.)
- **The second look.** After such a gap, while another box overlaps the subject's that by its size is less than 5 m nearer or farther away (and at most twice or half as tall, or cut by the edge of the picture), and after any missed picture if somebody of about their size (a factor of 2) was within a body height of them in the last second. It is a count of pictures, not a time: at 15 a
  second one missed picture is a gap of 0.13 s, and one in 20 is missed. From then on whoever is below 0.4 on average over 0.5 s is given up, and so is whoever is 0.15 below somebody else there who has 0.6 or more over 1 s. For 2.5 s, and on until they have 0.6 themselves (no score does not count as 0.6), at most
  12 s. The search then goes on from the state before the mix-up, and whoever was seen beside the wrong one only may be the right one again.
- **Somebody else's track that suddenly looks right.** Whoever was known as another person and all at once scores 0.6 and 0.3 more than their average before may be the owner who came back just where that person walked past: the track counts as new, and the subject may be found in it. (Before, an owner
  who came back beside somebody hidden for one picture was never found again.) A box without a score is not the subject's when the track of somebody with less than 0.4 on average fits it better.
- **Found where nobody stands.** When the subject is out of sight again for 0.5 s within a second after it was found, and somebody with 0.6 is elsewhere in the picture, the core goes back as well. (A turn of the camera had made pictures of two people into
  one: the vehicle flew to a place 14 to 30 m from anybody.)
- **The circle around everybody.** Whoever was in three pictures, or in that of the lock, has the subject's circle: not into it, room to stop behind them when they walk, never towards them inside it, never down in it. Until 3 s after the last picture when they walked, 10 s when they
  stood (slower than 0.5 m/s). Their distance comes from the height of the box for a body of 1.75 m, so 11 % of it are added: that covers people from 1.56 m up. A new lock does not end that, except for whoever is locked, nor does somebody else who comes into the picture near that place: after a missed picture a box of another size (by 30 %) more than 0.5 m and 15 % of the distance away starts
  a track of its own.
- **Inside such a circle already** the vehicle goes out of it at their own speed plus 1 m/s at most, only for people who are in the picture now, and not towards anybody nearer, nor towards anybody at all because they seem to walk away: the pace of a passer-by is known from a few pictures only. Between two people it does not shoot out sideways: together they ask for no more speed than one of
  them (2.2). Where circles, walls and what it cannot see leave no way it holds its place and its height. A shot or a path that is held waits: it slides round one person, and the route finder does not look for a way round a group.
- `lock()` starts anew for the subject. Everybody else in that picture is known at once, and who was known before stays so, the former subject among them.

## 3. Tests
Unit tests: `tests/test_obstacles.cpp`, `tests/test_mission.cpp`, `tests/test_wrong_inputs.cpp`, `tests/test_bystanders.cpp`. Flights with models of the ring, the scanner and the
detector, and people who disappear behind buildings or cross the picture: `sim/run_all.py`, 58 scenarios with both drones, five winds each; what each of them checks and how it
came out is in the tables of `README.md`. Every flight is also checked against the true heights: never above what was released, never above `max_alt_above_home`.

Tried and dropped: counting what the scanner hits below flight level as tall, so that the reach does not shrink when the vehicle leans
(crowns and branches were then reached too fast); climbing over something for a slightly better place in a shot; a ball as clearance, as
first specified (with a cylinder the limits to the sides and those up and down can be kept separately).
