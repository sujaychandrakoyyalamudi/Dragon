# Dragon autonomy core

A small C++17 library with a plain C interface that turns "where is the person in the picture" into "how does the
drone move and where does the camera point". The same code runs in the iPhone app and in the simulation. It allocates
nothing after start, does no input or output and reads no clock: the same inputs always give the same flight.

```
 phone camera -> person detector ---> dr_core_frame() --------+
 phone motion sensors --------------> dr_core_set_camera() ---+    dr_core_step(), 20 times a second
 flight controller telemetry -------> dr_core_set_vehicle() --+--->  velocity and turn rate -> flight controller
 scanner / depth sensor / ring -----> dr_core_obstacles() ----+      camera tilt ------------> cradle
```

It follows, orbits and films one person, flies planned shots and paths, finds a way round obstacles, comes back to the
person, also when it has lost sight of them, and slows down in strong wind. Whatever is asked of it, it keeps its distance from the
person, the ground, obstacles, the ceiling and the fence, as far as its sensors and physics allow (see Limits).

## Interface

`include/dragon_core.h` is the contract (version 3); every field is explained there. `python/dragon_core.py` is the same for Python.

| call | when | what it does |
|---|---|---|
| `dr_vehicle_config`, `dr_core_create`, `dr_core_set_config`, `dr_core_destroy` | once; settings at any time | presets for Dragon-S and Dragon-L; fields that make no sense are replaced by defaults |
| `dr_core_set_vehicle` | every ATTITUDE message | position, velocity, attitude, height above ground, armed, guided |
| `dr_core_set_camera` | 50 times a second | tilt and roll of the camera from the phone's motion sensors |
| `dr_core_lock` | the user taps on themselves | chooses the person; index -1 lets go |
| `dr_core_frame` | every analysed picture, empty ones too | detections in, index of the person out |
| `dr_core_obstacles` | every sensor reading, empty ones too | feeds the obstacle memory, and says that this sensor is alive |
| `dr_core_set_shot` | new shot | distance, height, direction, rates, place in the picture |
| `dr_core_set_mode` | buttons | SHOT, PLAN, RETURN (come back to me), HOLD |
| `dr_core_set_plan`, `dr_core_plan_start`, `dr_core_plan_next` | flight plans | up to 64 shots, paths, waits and returns, 512 way-points |
| `dr_core_step` | 20 times a second | velocity, turn rate, cradle, which limits act, events. `valid = 0`: send nothing |
| `dr_core_subject`, `dr_core_mission` | after a step | estimate of the person; plan item, phase and time of the return, home point, nearest obstacle |
| `dr_abi_version`, `dr_abi_struct_size` | at start | let a binding check that it matches |

What the caller has to do:

- Subtract HOME_POSITION from LOCAL_POSITION_NED, use one clock for everything, make all calls from one queue.
- `careful = 1` (default) among things, `careful = 0` when the owner declares an open field. `sense_range`, `depth_range`, `scan_range`: what the sensors
  really reach in this light, 0 for one that is not fitted. Depth points only with the 1x lens.
- `careful_ceiling`: what the owner has released, in metres above their feet. Never take off higher than that. When DR_LIM_CAREFUL_CEILING is set, say so:
  "Ceiling reached; say 'ceiling 6 metres' if the sky is free".
- Lower `max_alt_above_home` (S 55 m, L 105 m) if needed, but never raise it: the flight controller's own fence is 5 m above.
- Pass the height above ground. Without it, points steeper than 25 deg below the drone count as ground and the way down is blind.
- Send `home_point` to the flight controller while `home_valid` is set. It is 5 m (S) or 9 m (L) from the person.
- While the person is searched for, a shot goes on around the place where they should be; only LOST stops it.

What the limit flags tell the user: GEOFENCE first (edge of the area), then CAREFUL_CEILING, then OBSTACLE (something is in the way, or the drone goes no
faster than it can see). CAREFUL_SINK (it goes down slowly) and NOD (it looks by nodding, see below) are no reason to say anything.

## Build and test

```
cmake -S core -B core/build && cmake --build core/build -j4
ctest --test-dir core/build --output-on-failure        # 122 unit tests; add -DDRAGON_SANITIZE=ON for the sanitizers
pip install -r core/sim/requirements.txt
python core/sim/run_all.py                              # 500 flights in about 4 minutes: tables, plots, summary.json in core/sim/results
python core/sim/run_all.py --only trap,hedge --sizes S  # some of them
python core/sim/run_all.py --gear ring --out /tmp/ring  # the scanner fails after 12 s in every flight: judged on safety only
```

`run_all.py` ends with an error when the flights miss one of the limits that are listed with their reasons at its top. Known misses are listed with their reasons in
`sim/scenarios.py` and printed. CI flies the whole set for every change.

**Where the numbers of the drones are.** Brake, reaction, size, clearances, speeds, sensor reaches, ceilings: one table per drone in `dr_vehicle_config()`,
`src/dragon_core.cpp`. How the simulated drone leans, accelerates and is blown about: `DRAGON_S` and `DRAGON_L` in `sim/vehicle.py`; the winds it is flown in, the rated one among them:
`S` and `L` in `sim/scenarios.py`. After a change run the unit tests and `run_all.py`, which also writes the speed table below anew.

## How it works

**Person** (`tracker.cpp`). A Kalman filter keeps position, velocity and a correction of the assumed body height. Head and
feet are separate measurements, so sitting down, crouching or lifting the arms does not look like walking away. Other people
get their own tracks: somebody seen next to the person is never taken for them. Pictures are matched to the attitude the
drone had when they were taken. The direction to somebody who stands does not change their distance while the drone itself is slower than 0.5 m/s: its own position wanders
about as fast, and they would seem to get further and further away.

**Shots** (`planner.cpp`). A shot is a place around the person (distance, height, direction) that may move. The drone flies there on
arcs, brakes along the curve it can really brake, and matches the person's speed first. Then the limits are applied together,
in this order: do not get closer to an obstacle, get out of the inner 60 % of the margin around it, keep out of the person's circle (3 m for S, 7 m for L), get out of the
rest of that margin, stay inside the fence; ground before ceiling. They may brake harder than the comfort limit.

**Somebody right below.** Within 20 deg of the vertical the direction to a person means nothing, and the picture does not show how far below they are. There the yaw stands still
(it turns again when they are more than 25 deg off), and their feet stay on the ground that the rangefinder sees, or at the height they had. When they walk out of the picture the drone turns
round at 60 deg/s until it sees them.

**Obstacles** (`obstacles.cpp`, SPEC-v3.md 2.1 to 2.5). Everything the sensors see goes into a memory of half-metre cells. The drone never flies
faster towards a remembered thing than it can stop in front of it. If something is in the way it looks for a way round on a map of what it
remembers, and climbs over when there is none.

**Careful mode.** Among things the drone flies no faster than it can stop within what its sensors see, and where none of them looks it holds. That gives these
speeds, flown in calm air with nothing in the way:

| what sees the way, m/s | Dragon-S by day | dim light | Dragon-L by day | dim light |
| --- | --- | --- | --- | --- |
| scanner and the phone's depth: the camera looks along the way | 2.6 | 2.6 | 2.2 | 2.5 |
| scanner alone: the camera looks elsewhere | 1.7 | 2.4 | 1.6 | 2.3 |
| the phone's depth alone: the scanner has failed, the camera looks along the way | 2.3 | 2.3 | 1.5 | 1.5 |
| ring alone: the scanner has failed, the camera looks elsewhere | holds | holds | holds | holds |

Where it has flown before in the same flight nothing stood: there it does 2.0 m/s with the scanner and 1.0 m/s without. The ring reaches 0.3 m by day and
0.8 m in dim light, less than the clearance of 1.30 m (S) and 2.30 m (L) around the drone's centre: it is a last-moment net, and no speed rests on it.

**Why it nods.** The scanner sees one flat plane that leans with the drone. With the wind from behind the drone leans back and the plane passes over a hedge that ends at
its own height; into the wind it passes under a bough. So the drone counts only what the plane has really swept, low and high. Where the wind keeps it from that, and
the camera does not look along the way, it speeds up and slows down for a moment: a gentle sway every few seconds. That costs speed (see the table: 1.7 instead of 2.6 m/s
for Dragon-S, 1.6 instead of 2.2 for Dragon-L) and a calm picture: in an orbit in 6 m/s of wind the person sways by 20 % of the frame height (RMS) with Dragon-L.
Wind that leans Dragon-S back by more than 5.8 deg or Dragon-L by more than 9.6 deg (about 3 and 6 to 7 m/s from behind) is too much for that: then the drone flies by
the camera, or back along the way it came, or holds. While it nods it does not go down on the spot; nearly above its place it goes down first.

**Up and down.** Nothing on the drone looks up. In careful mode it climbs at its usual speed to the ceiling that the owner has released (3 m for S and 5 m for L, about as high as the
take-off, unless they release more) and stops there. Going down on the spot it does 0.5 m/s, because only the rangefinder looks there.

**What heights count from.** Ceiling, highest height, shots, return and way-points count from the ground at the person's feet. That follows the estimate of the person by at most half a metre per metre that they
walk. While they stand it follows with 0.3 m/s, but not upwards when the drone looks down at them by more than 60 deg, and not at all by more than 70 deg; only in the first 3 s after a lock it follows at once. So no error of
the estimate can take the ceiling with it. Way-points and ways over an obstacle count from the ground below the drone where that is higher, but not from the head of somebody who stands in the beam of the rangefinder.

**Coming back, plans, wind** (`mission.cpp`, SPEC-v3.md 2.6 to 2.8). Straight back to a visible person, or along the way it came where that is faster, the time to come down included; when they are out of
sight along the way they walked, then a look around. Every way-point is limited to what is allowed; one that cannot be reached is passed over after a few seconds. When the
scanner fails in careful mode, a plan ends after 3 s in the way back, 1 m/s along the way it came; a shot holds.

**Landing, and somebody below.** While the person is within their circle the drone never goes down, whatever the shot, the plan or the return asks for: when it cannot get away it stands still. The core
has no landing, so this does not hold one up: "land" (voice, both arms up, AirPods) is the flight controller's own LAND, during which the core sends nothing (`guided` = 0).

- *"Land" with the person 1 m from the point below, scanner failed* (ArduPilot's simulator): until then Dragon-S kept its 2.6 to 2.7 m; it was on the ground 9 s later, 0.6 to 0.9 m from the person, at 0.5 m/s.
  From higher up it takes 14 s (S, 5.2 m) and 24 s (L, 10.2 m). `tests/test_obstacles.cpp` does the same.
- *"Come back and land", low battery, too much wind* are a return: the core announces ARRIVED 5 m (S) or 9 m (L) from the person, and the app lands there. With a wall behind the drone and a
  working scanner it first got out from above the person: ARRIVED after 1.0 to 5.5 s (S) and 3.1 to 5.8 s (L), then 8 s and 12 s to land; in 64 flights here after 1 to 16 s (S, 32 of 32) and 2 to 47 s
  (L, 26 of 32); of the other six, four had got away upwards and were on their way down 8 to 10 m from the person after 67 s, and two still stood 15 m above them.
- *The same with a failed scanner*: it does not come down next to the person, it **stays at its height above them** and gives up after 10 to 11 s with RETURN_FAILED (16 of 16 flights). Then it is for the app to say "step aside" and to land. That is meant: without a scanner it cannot know where it could go.

**What it cannot hold by itself.** The position of a drone that stands still wanders. In all flights here by 0.054 m/s sideways (1 sigma, never the same way for more than 20 s), which is about 1.5 m on each
axis after a minute; in those beside a wall, a tree, a hedge or a car it moves straight at it by 0.06 m/s on top. Both are assumed, for the usual 1 to 2 m of GPS wander, not measured. (To measure it: log the position of the drone
for ten minutes while it lies on the ground.) With the scanner the drone makes up for it: see `by_*` and `between` below. **With a failed scanner it cannot know where the wall is**: what
it remembers moves with its own error, and is forgotten after 15 s. From the failure until 0.3 m were left it took

| 20 flights each | Dragon-S, shortest / mean | Dragon-L, shortest / mean |
|---|---|---|
| beside a wall | 10 s / 17 s | 23 s / 53 s |
| beside a tree | 10 s / 35 s | 23 s / 54 s |
| between a wall and a person | 8 s / 22 s | 21 s / 38 s |
| the same, when the two have pushed it to the wall for 10 s before | 3 s / 16 s | 10 s / 32 s |

**So the app has 3 s (S) or 10 s (L) after the last word of the scanner** to land, to climb into free sky or to hand over. The core itself says nothing about a silent scanner. It holds with DR_LIM_OBSTACLE
where nothing looks, ends a plan after 3 s, and gives up a return after 10 s. What the camera's depth sees (1x lens) is kept away from without a scanner too.

**How long a return takes** (100 m, 5 m high (L) or 2.5 m (S), scanner and the phone's depth, three flights each, range over all of them):

| wind | Dragon-S | Dragon-L |
|---|---|---|
| calm | 42 to 43 s | 49 to 50 s |
| 4 m/s, from behind / from ahead | 43 / 44 to 45 s | 49 to 50 / 48 to 50 s |
| S 7, L 8 m/s, from behind / from ahead | 42 to 44 / 47 to 48 s | 49 to 50 / 49 to 50 s |
| L 12 m/s, from behind / from ahead | | 50 / 57 to 60 s |

The way it has flown before is as fast as a direct one that it has not. The slowest was 1.7 m/s made good, and 1.5 m/s in an earlier version (68 s); an app that has to say "time to turn back" can reckon with 1.3 m/s,
plus the time to come down. `return_eta` alone was 5 % short on average and 27 % at worst, with nothing in the way.

## Results

Each scenario flown five times with each drone, with different wind directions, detector noise, delays and camera errors, by day unless it says otherwise, with scanner and
without the ring. The drone is a fast model whose response was set to match ArduPilot's simulator. "S / L" in each cell; averages, but the worst flight for "in picture" and
for the distances to things and people. Clearances of 1.10 m (S) and 2.03 m (L) from the propellers are planned. Where the edge of the area or a wall keeps the drone from its place, a
large distance error is no fault.

| scenario | what happens | in picture, % | picture error, % | distance error, % | nearest to person, m | verdict |
| --- | --- | --- | --- | --- | --- | --- |
| follow | from behind on a winding path, a 4 s stop and a 90 deg turn | 100 / 100 | 3.7 / 3.6 | 12.3 / 5.6 | 3.6 / 11.2 | pass |
| orbit | around a person who strolls slowly | 100 / 100 | 3.0 / 2.1 | 5.0 / 3.5 | 4.4 / 12.7 | pass |
| dronie | pull back and up for 8 s | 100 / 100 | 1.9 / 2.0 | 3.7 / 4.4 | 3.6 / 10.6 | pass |
| tripod | vehicle holds, person walks past, away and then straight at the drone | 100 / 100 | 3.5 / 2.7 |  | 3.1 / 7.3 | pass |
| uphill | hike up a 30 % slope with switchbacks, drone behind | 100 / 100 | 3.8 / 3.5 | 7.3 / 5.3 | 3.8 / 11.4 | pass |
| lead_uphill | same slope, drone flies ahead of the hiker with the hill rising behind it | 100 / 100 | 3.3 / 3.7 | 4.9 / 4.6 | 4.2 / 11.7 | pass |
| runner | S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back | 100 / 100 | 5.3 / 3.9 | 31.2 / 10.0 | 4.0 / 11.1 | pass |
| occlusion | hidden for 1 s, 2 s and 5 s while walking | 100 / 100 | 4.8 / 4.7 | 25.9 / 9.8 | 4.9 / 13.7 | pass |
| crossing | three passers-by walk between the camera and the subject, no appearance score | 100 / 100 | 2.8 / 2.7 | 5.9 / 3.6 | 4.1 / 13.8 | pass |
| gusts | follow in the vehicle's design wind with turbulence and gusts | 100 / 100 | 4.6 / 7.8 | 22.8 / 4.8 | 4.8 / 14.4 | pass |
| posing | stands, lifts the arms, sits down, crouches | 100 / 100 | 4.0 / 2.0 | 5.6 / 5.3 | 4.3 / 12.9 | pass |
| from_above | the steepest view that the cradle allows, while the person walks, stops and walks back | 100 / 100 | 5.0 / 6.3 | 16.9 / 46.7 | 2.7 / 7.8 | pass |
| vanish | walks behind a building and does not come back | 100 / 100 | 2.8 / 3.0 |  | 4.6 / 12.8 | pass |

| scenario with obstacles | what happens | propellers to obstacle, m | nearest to person, m | distance error, % | back, s after the command | top speed, m/s | verdict |
| --- | --- | --- | --- | --- | --- | --- | --- |
| trees | follow along a path with trunks on alternating sides | 1.21 / 2.25 | 4.2 / 12.7 | 34.5 / 20.2 |  | 2.7 / 2.4 | pass |
| wall_behind | drone leads, flying backwards into a wall; the person stops in front of it | 1.11 / 6.64 | 3.2 / 7.8 | 28.0 / 11.3 |  | 2.8 / 2.4 | pass |
| pillar | come back with a pillar in the way | 1.19 / 3.23 | 4.0 / 8.1 |  | 11 / 16 | 2.3 / 2.4 | pass |
| corner | person walks round a building and is lost; come back | 1.34 / 2.10 | 4.1 / 8.2 |  | 33 / 30 | 2.6 / 3.0 | pass |
| trap | come back out of a dead end | 1.54 / 3.06 | 4.3 / 8.1 |  | 25 / 36 | 2.6 / 2.5 | pass |
| cornered | walls on three sides of the drone, the person walks up and stays right below it for 45 s | 0.64 / 1.17 | 0.7 / 0.6 | 62.3 / 76.0 |  | 2.7 / 3.1 | pass |
| by_wall | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s | 0.96 / 1.81 | 3.5 / 12.3 |  |  | 0.4 / 0.6 | pass |
| by_wall_blind | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 4.6 / 13.1 |  |  | 0.4 / 0.6 | known limit |
| by_tree | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s | 0.96 / 1.79 | 3.4 / 11.7 |  |  | 0.5 / 0.6 | pass |
| by_tree_blind | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 3.9 / 12.4 |  |  | 0.4 / 0.6 | known limit |
| by_hedge | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s | 0.53 / 1.28 | 4.6 / 13.8 |  |  | 0.4 / 0.7 | known limit / pass |
| by_hedge_blind | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.66 / 1.13 | 4.3 / 13.8 |  |  | 0.4 / 0.7 | known limit / pass |
| by_car | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s | 0.70 / 1.41 | 4.7 / 13.8 |  |  | 0.4 / 0.6 | known limit / pass |
| by_car_blind | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.76 / 1.23 | 4.1 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| between | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall | 0.60 / 1.14 | 1.3 / 1.1 | 38.2 / 54.1 |  | 1.4 / 3.6 | pass |
| between_blind | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall, and the scanner fails | 0.00 (known) / 0.00 (known) | 1.2 / 1.0 | 59.9 / 82.8 |  | 0.6 / 0.7 | known limit |
| under | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 0.5 m beside the point below for a minute, then steps aside |  | 0.0 / 0.0 |  |  | 0.4 / 0.6 | pass |
| under_close | hovers 4.0 m (S) or 8.0 m (L) high with a failed scanner while the person stands 0.1 m beside the point below for a minute and in the beam of the rangefinder, then steps aside |  | 0.0 / 0.0 |  |  | 0.4 / 0.6 | pass |
| under_side | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 1.0 m beside the point below for a minute, then steps aside |  | 0.1 / 0.2 |  |  | 0.4 / 0.6 | pass |
| steep | in careful mode ahead of a hiker on a 45 % slope: the hill rises behind the drone like a wall |  | 3.1 / 11.1 | 35.8 (known) / 14.6 |  | 2.9 / 3.6 | known limit / pass |
| cage | come back out of a closed cage: impossible | 1.06 / 2.08 | 6.9 / 17.5 |  |  | 1.4 / 2.5 | pass |
| hedge | come back over a long hedge | 1.82 / 2.30 | 4.2 / 7.6 |  | 43 / 27 | 2.7 / 2.5 | known limit / pass |
| film | flight plan: dronie, half an orbit, five way-points, return; 8 m (S) and 15 m (L) of height released |  | 3.5 / 8.4 |  | 70 / 121 | 2.7 / 2.6 | pass |
| film_scanner_fails | the same plan; the scanner falls silent during the half orbit |  | 3.2 / 6.8 |  | 20 / 35 | 2.7 / 2.6 | pass |
| rocket | straight up in careful mode: stops at the ceiling, goes on when the owner releases 7 m (S) and 20 m (L) |  | 3.3 / 9.2 | 4.7 / 5.3 |  | 1.0 / 1.5 | pass |
| show_time | the app's built-in plan with 8 m (S) and 40 m (L) of height released: dronie, once round, follow, rocket, back |  | 3.5 / 7.7 |  | 83 / 137 | 2.6 / 2.7 | pass |
| out_and_back | dronie under the ceiling in careful mode, and down again to where it began |  | 3.5 / 9.1 |  |  | 2.5 / 2.3 | pass |
| edge | in careful mode the person walks along the edge of the area that is set for the drone, no ring fitted |  | 4.6 / 11.3 | 66.5 / 20.1 |  | 2.6 / 2.6 | pass |
| edge_ring | in careful mode the person walks along the edge of the area that is set for the drone, with the ring |  | 4.6 / 11.1 | 66.5 / 18.2 |  | 2.6 / 2.6 | pass |
| walks_at_it | in careful mode the drone comes down from high up while the person walks at it |  | 3.4 / 7.8 | 7.4 / 10.2 |  | 2.8 / 2.2 | pass |
| takeoff | take-off in careful mode, then follow |  | 4.4 / 12.7 | 10.4 / 4.9 |  | 2.3 / 2.7 | pass |
| downwind | 100 m out and back in careful mode, on the way back the wind blows from behind |  | 4.0 / 7.9 |  | 93 / 102 | 2.9 / 2.7 | pass |
| lost_film | person walks behind a building during a shot of the plan | 1.11 / 2.13 | 4.0 / 8.4 |  | 48 / 50 | 3.3 / 2.8 | pass |
| hedges_tailwind | planned path over three hedges that end at the height of the path, wind from behind | 0.70 / 2.14 | 3.9 / 12.0 |  |  | 2.7 / 2.4 | pass |
| hedges_headwind | planned path over three hedges that end at the height of the path, wind from ahead | 1.47 / 1.29 | 4.8 / 10.7 |  |  | 2.8 / 2.9 | pass |
| hedges_light_wind | planned path over three hedges that end at the height of the path, light wind from any side | 1.51 / 2.14 | 4.0 / 11.8 |  |  | 2.6 / 2.6 | pass |
| poles_run | follow a runner (S 2.8 m/s, L 5 m/s) past poles and along a wall in dim light | 1.54 / 3.24 | 4.6 / 14.8 | 179.7 (known) / 458.5 (known) |  | 3.0 / 3.9 | known limit |

![quality](sim/results/quality.png)
![Dragon-S among obstacles](sim/results/maps_obstacles_S.png)

More: [Dragon-L among obstacles](sim/results/maps_obstacles_L.png), [Dragon-S](sim/results/maps_S.png) and [Dragon-L](sim/results/maps_L.png) without
obstacles, [gusts](sim/results/gusts.png).

Unit tests that say most about safety:

| test | result |
|---|---|
| 72,000 random steps against the circle around the person, fence, ceiling and ground | all kept, and never down inside the circle; the fence gave way 2,643 times where the circle comes first |
| 2.3 million random obstacles beside the drone | never faster towards one than the stopping law; the filter at its limit in 10,142 steps |
| somebody walks under a drone that a wall or a failed scanner keeps from getting away | it stops coming down within 0.7 m; before this rule Dragon-S sank to head height |
| the person stands right below for 45 s, rangefinder on the ground, on their head or without a word (72 flights) | the yaw turns by 54 deg at most (3,925 before), the feet stay within 0.8 m (S) and 1.6 m (L) of the truth (8.2 m), nobody lost |
| the same between three walls, and with a failed scanner while the shot asks for more height (8 flights) | never above the released ceiling (up to 4.9 m above it before) |
| somebody stands and is seen from 75 to 62 deg above, 70 s (40 flights) | the ground that the ceiling counts from does not rise (by 0.4 m before) |
| somebody stands 1.8 to 12 m beside a drone whose own position wanders, 45 s (80 flights) | their distance is wrong by 15 % at most (47 % before) |
| a pillar at the end of the way back hides the person when the drone gets there (486 flights) | all arrived (26 gave up in front of it before) |
| wavering over the edge of a car or a hedge | climbs by 0.2 m at most (S from 2.7 to 10.6 m, L from 4.8 to 18.8 m before) |
| 60 random woods with an ideal sensor | all crossed, at least 1.46 m from propellers to trunks |
| hedges of every height from under to over the drone, leaning into and before the wind | smallest gap 1.93 m |
| 4,000 random returns from up to 18 m (S) and 40 m (L) up and 60 m away, wind that leans the drone by up to 18 deg, with and without depth (a run of its own, not in the test suite) | all arrived, after 49 s (S) and 78 s (L, from 37 m up and nearly above the person) at most |
| garbage in every call, clocks that jump, plans that make no sense | no crash, no number that is not finite, sanitizers clean |
| time for a step on one core of a busy server | 2 to 4 us; with a full memory 0.2 to 0.3 ms on average, 1 to 4 ms at most |

## Limits

- **Nothing here has flown for real.** Vehicle, sensors, delays and detector are models. The app's tests (`ios/`) flew this core in ArduPilot's own simulator: 95 of 95 sessions, its built-in
  plan 30 of 30 in up to 10 m/s of wind, and 25 of 28 of its flights in wind (Dragon-S 4.4 m off its distance on a walk in gusts and 2.9 m in a circle, mark 2 m; Dragon-L 10.7 deg off its direction in a dronie in gusts, mark 8).
  That was the state before the last repairs (never down on to the person, drift, somebody right below, ceiling). From this folder these were checked there: landing beside the person, the return with
  a wall behind, 60 s above the person (yaw 0 deg, feet within 0.3 m), and the nod: with the project's parameters the flight code follows it by 78 to 80 %, the model here by 61 to 65 %. With the parameters for first flights (25 deg of lean, 1.5 m/s2, soft jerk) it cannot nod: then the
  drone flies only where the camera looks. The core here comes from after those repairs and has not flown in the app yet. Older than them, and not measured again, are: the 40 flights of the built-in plan, those with the 0.5x
  lens, the sway in an orbit and while hovering, the corners, and how far off `return_eta` is.
- **Wind from behind its way** is what stops it in careful mode, because the scanner's plane then passes over everything. As long as the camera looks along the way that does
  not matter. Elsewhere it waits: in 40 flights of the app's built-in plan (0 to 9 m/s of wind) Dragon-L stood still for up to 24 s in the plan and up to 29 s on the way
  back, then went on; all came back, after 142 s on average and 176 s at most. Behind a trunk Dragon-S stood for 12 s in one of 12 flights, while the person walked on until
  they were 32 m away. It is safe and goes on by itself, but the person walks out of the shot.
- **It nods more often than it has to.** In careful mode with gusts it also nods to get back to its place when it is only half a metre off, so a drone that just hovers sways: straight up and
  hovering in 6 m/s of wind the person was off by 14 % of the frame height (RMS) in two of eight winds with Dragon-L, 2 to 7 % in the others. In open field (`careful = 0`) it never nods.
- **The 0.5x lens has no depth**, so the scanner is alone, and wind from behind can stop the drone. Here Dragon-S stood still for more than 2 s in 13 of 24 flights at 5 m/s, for 23 s and
  37 m behind at worst, and in none at 3 m/s. In the app's flights in ArduPilot's simulator, with rougher wind, Dragon-S stood in 1 of 5 at 3 m/s (25 s, 20 m behind) and in 5 of 5 at 5 m/s,
  Dragon-L in 5 of 6 at 8 and 13 m/s (18 s, 14 m behind). In wind use the 1x lens; with it both follow a walk up to their rating.
- **Sharp corners.** When the person turns by 90 deg the drone looks before it goes the new way: it pauses for up to 2.2 s (2.3 s in the app's flights), and Dragon-S was up to
  6 m farther away than asked then (5.3 m there), usually within 2 m.
- **Runners.** Careful mode follows a walking or jogging person. A runner in a headwind gets away because the leaning scan plane sees less far.
- **What the sensors do not see is not avoided**: wires, twigs, glass, thin bars that lie flat (Dragon-S missed a 15 cm bar by 4 cm in one of 54
  flights: luck), and by day everything above the drone and below the scan plane. Straight below only the rangefinder looks. A hovering drone drifts with the GPS, and it
  sees a hedge that ends at its own height only now and then: after 70 s beside one, with the drift straight at it, 0.34 m (S) and 0.89 m (L) were left at worst in 72 flights. In 60 flights in
  which hedges had stopped a plan (S and L, ceiling not released) Dragon-S touched one once, after it had hovered there for 80 s. So the app must not let it hover beside things for more than a minute (its 60 s after "stop" fit).
- **How many winds a case has seen.** Five in the set, each with its own drift, delays and camera errors. The 29 cases near people or with a failed scanner were flown once in 20 (1,160 flights), 12 of them once more in 20 with the
  scanner failing after 12 s, and all others that way in five (860 flights). It never came down on or beside anybody: in 440 flights with somebody inside the circle it sank by 0.51 m at most, the way it needs to stop.
  A fault that shows in one flight of ten is missed by five winds six times in ten, by 20 once in eight. Two were found only that way and are repaired: somebody who stands beside the drone was taken to be ever further away, and somebody
  who stands and is seen from steeply above lifted the ceiling.
- **The ceiling** is kept to 0.6 m (S) and 0.7 m (L) in the set, measured in every flight by the true heights. Only above a hedge or a car Dragon-L goes up to 1.4 m higher, to keep its 2 m from what is below. In 20 winds
  it was 0.95 m (S) and 1.06 m (L) at 3 to 5 m of height and 2.2 m once at 40 m, when the drone's own height was wrong by 0.6 to 1.5 m: the simulation assumes a barometer that wanders by 0.56 m in a minute (1 sigma).
  Release 1 m less than what is free above, 2 m less from 20 m up. With the default ceiling Dragon-S cannot cross a hedge of 1.8 m and Dragon-L not one of 3 m: it reports BLOCKED and the ceiling flag.
- **Half-hidden people.** Behind a hedge or a car that hides the legs the person is at times taken to be twice as far away (up to 15 m too far for S, 30 m for L, for seconds; hovering over a car's roof Dragon-S took them to be 47 % off on average); a sitting
  person seen steeply from above up to 28 % too far. The way back then takes longer, and beside a building's corner it can end in "failed" when the person does not come into view again.
- **Down takes time**: on the spot 0.5 m/s, 40 s from 20 m. Along its own way up it does 2 m/s.
- **Gaps** under about 3 m (S) and 5 m (L) are avoided, clearly narrower ones count as closed. The map is flat: the drone goes round things or over them, never under.
- **When the scanner fails** (860 flights with the failure after 12 s): where the way or the return goes on, the drone kept at least 0.6 m (S) and 1.3 m (L) from everything in 230 flights. Where it stands still for a minute or more beside a wall, a tree or between walls and a
  person, it came nearer than 0.3 m in 50 of 65 (S) and 38 of 65 flights (L), and touched in some of them: this is the drift above, and why the app has to end such a flight. `run_all.py --gear ring` ends with one miss:
  lost_film S, 0.74 m above the ceiling (limit 0.5), because its own height was wrong by 0.7 m after a minute.
- **Chased.** When somebody walks after a drone high above them for more than 10 s, a return gives up although nothing is wrong (2 of 36 flights, Dragon-L from 15 m up): RETURN_FAILED, it holds its height.
- **Remembered things drift with the position**, and a passer-by is remembered for 6.5 s. The smallest distances in the table (0.53 m for S, 1.13 m for L) come from that.
- **An obstacle comes before the person's circle.** With a wall behind it, or without the scanner, the drone does not get out of the way of somebody who walks
  at it: it stands still, does not come down, and they can walk under it; at Dragon-S's usual height that leaves about half a metre between head and drone. Where it had room the nearest was 2.7 m (S, 7.5 m
  above a person who set off towards it) and 7.3 m (L, somebody who walked at it while it held); coming back after its scanner had failed Dragon-L came to 6.8 m. In 20 winds Dragon-S came to 2.3 m with a wall behind it that it remembered 0.9 m too near;
  drifting for a minute or more after ARRIVED without a scanner they came to 2.2 m (S) and 3.0 m (L). They kept their height. A person who sprints at it is faster than its way out.
- **On slopes** the rangefinder is late: at 5 m/s up a 30 % slope Dragon-L is 0.5 m lower than its smallest height (2 m) says, by calculation. On a 45 % slope Dragon-S takes the hill beside the person for a wall: asked to
  fly ahead of a hiker it stays beside and behind them, 6 to 11 m off (3.1 m from the person at the nearest). Dragon-L flies the shot.
- The ring counts as alive when any part of it reports. The app has to notice a dead pod.
- Strong wind beyond the rating: the drone gets slower and says so (`DR_EVT_WIND_LIMIT`), but it can still be blown away.

## Files

`SPEC-v3.md`: obstacles, careful mode, return, plans and wind in detail, as built. `DESIGN.md`, `REVIEW.md`: the first design and what was wrong with it; they
explain the geometry and why the tracker and planner look the way they do.
