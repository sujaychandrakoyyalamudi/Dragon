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
person, from everybody else in the picture, the ground, obstacles, the ceiling and the fence, as far as its sensors and physics allow (see Limits).

## Interface

`include/dragon_core.h` is the contract (version 3); every field is explained there. `python/dragon_core.py` is the same for Python.

| call | when | what it does |
|---|---|---|
| `dr_vehicle_config`, `dr_core_create`, `dr_core_set_config`, `dr_core_destroy` | once; settings at any time | presets for Dragon-S and Dragon-L; fields that make no sense are replaced by defaults |
| `dr_core_set_vehicle` | every ATTITUDE message | position, velocity, attitude, height above ground, armed, guided |
| `dr_core_set_camera` | 50 times a second | tilt and roll of the camera from the phone's motion sensors |
| `dr_core_lock` | the user taps on themselves | chooses the person; index -1 lets go. Whoever else is near stays known |
| `dr_core_frame` | every analysed picture, empty ones too, and in every state | detections in, index of the person out; the drone keeps clear of everybody else in it |
| `dr_core_obstacles` | every sensor reading, empty ones too | feeds the obstacle memory, and says that this sensor is alive |
| `dr_core_set_shot` | new shot | distance, height, direction, rates, place in the picture |
| `dr_core_set_mode` | buttons | SHOT, PLAN, RETURN (come back to me), HOLD |
| `dr_core_set_plan`, `dr_core_plan_start`, `dr_core_plan_next` | flight plans | up to 64 shots, paths, waits and returns, 512 way-points |
| `dr_core_step` | 20 times a second | velocity, turn rate, cradle, which limits act, events. `valid = 0`: send nothing. That also comes once after a time that does not fit, as after a pause of more than 0.5 s |
| `dr_core_subject`, `dr_core_mission` | after a step | estimate of the person; plan item, phase and time of the return, home point, nearest obstacle |
| `dr_abi_version`, `dr_abi_struct_size` | at start | let a binding check that it matches |

What the caller has to do:

- Subtract HOME_POSITION from LOCAL_POSITION_NED, use one clock for everything, make all calls from one queue.
- `careful = 1` (default) among things, `careful = 0` when the owner declares an open field. `sense_range`, `depth_range`, `scan_range`: what the sensors
  really reach in this light, 0 for one that is not fitted. Depth points only with the 1x lens.
- `careful_ceiling`: what the owner has released, in metres above their feet. Never take off higher than that. When DR_LIM_CAREFUL_CEILING is set, say so:
  "Ceiling reached; say 'ceiling 6 metres' if the sky is free".
- Lower `max_alt_above_home` (S 55 m, L 105 m) if needed, but never raise it: the flight controller's own fence is 5 m above.
- Give everybody in the picture an `appearance`, 0 to 1: how much they look like the owner. It decides who is taken for them after a gap (below). Compare often, every 0.2 s, while anybody else
  is near, and for 12 s after a gap. In the pictures between two comparisons repeat the last result for that person, for 1 s at most; send NaN only for somebody never compared, or the core may take somebody close beside the owner for them in between. Learn the owner from every side first (let them turn round once): below 0.25 a box is never theirs, not even in plain view. Without a score the core goes by the place alone.
- On DR_EVT_RANGEFINDER say "The height sensor is not working. Please land and clean it."
- Pass the height above ground, NaN when the sensor has no reading. Without it, points steeper than 25 deg below the drone count as ground and the way down is blind.
- Send `home_point` to the flight controller while `home_valid` is set. It is 5 m (S) or 9 m (L) from the person.
- While the person is searched for, a shot goes on around the place where they should be; only LOST stops it.

What the limit flags tell the user: GEOFENCE first (edge of the area), then CAREFUL_CEILING, then BYSTANDER ("Somebody is in my way, I wait"), then OBSTACLE (something
is in the way, or the drone goes no faster than it can see). CAREFUL_SINK (it goes down slowly) and NOD (it looks by nodding, see below) are no reason to say anything.

## Build and test

```
cmake -S core -B core/build && cmake --build core/build -j4
ctest --test-dir core/build --output-on-failure        # 166 unit tests; add -DDRAGON_SANITIZE=ON for the sanitizers
pip install -r core/sim/requirements.txt
python core/sim/run_all.py                              # 580 flights in 4 to 9 minutes: tables, plots, summary.json in core/sim/results
python core/sim/run_all.py --only trap,hedge --sizes S  # some of them
python core/sim/run_all.py --gear ring --out /tmp/ring  # the scanner fails after 12 s in every flight: judged only on how near it comes
python core/sim/run_all.py --looks dim --out /tmp/dim   # the owner in poor light; late, blank and none: other scores of the app
```

`run_all.py` ends with an error when the flights miss one of the limits that are listed with their reasons at its top. **There is a list of known misses**, `KNOWN_MISSES` in the same file: what
is not good enough yet, with the figure measured in five and in 20 winds. Each is printed as "known miss" with its reason and does not make the run fail, unless it gets worse than listed by more
than it differs between sets of five winds. CI flies the whole set for every change.

**Where the numbers of the drones are.** Brake, reaction, size, clearances, speeds, sensor reaches, ceilings: one table per drone in `dr_vehicle_config()`,
`src/dragon_core.cpp`. How the simulated drone leans, accelerates and is blown about: `DRAGON_S` and `DRAGON_L` in `sim/vehicle.py`; the winds it is flown in, the rated one among them:
`S` and `L` in `sim/scenarios.py`. After a change run the unit tests and `run_all.py`, which also writes the speed table below anew.

## How it works

**Person** (`tracker.cpp`). A Kalman filter keeps position, velocity and a correction of the assumed body height. Head and
feet are separate measurements, so sitting down, crouching or lifting the arms does not look like walking away. Pictures are matched to the attitude the
drone had when they were taken. The direction to somebody who stands does not change their distance while the drone itself is slower than 0.5 m/s: its own position wanders
about as fast, and they would seem to get further and further away.

**Who is the person after a gap.** Up to half a second out of sight: whoever is where they should be. After that metres count, not places in the picture. With a score of 0.6 or more it may be anybody who can have
walked there by then, below 0.4 nobody. In between, or without a score, it is only somebody within 5 m of the way on which they were, and after 2 s only when nobody else comes into question. Then it also takes three pictures in
a row. Whenever somebody else may have taken their place (a gap, a box that overlaps theirs and by its size is less than 5 m nearer or farther away, a missed picture while somebody of their size was beside them) there is a second look: whoever falls
below 0.4, or scores 0.15 less than somebody else there who has 0.6, is given up again. The doubt lasts until they reach 0.6 themselves (no score is not enough), 12 s at most. A box without a score is not theirs when the way of somebody who looked wrong leads to it, and
somebody else's box that all at once looks like the owner is put in question as well: the owner may have come back just where somebody walks past. When the person is not where the core has "found" them it lets go after 0.5 s and looks
again.

**Everybody else** in the picture has a track as well (up to 12 people, those nearest to the drone), and from their third picture on the same circle as the person: the drone does not fly into it, and inside it never goes down. It is kept
until 3 s after the last picture when they walked, 10 s when they stood, also when the user taps anew or somebody else comes into the picture there. Their distance comes from the height of their box; 11 % are added for people who are shorter than 1.75 m, down to 1.56 m. When the
drone is inside such a circle it goes out of it slowly, 1 m/s faster than they walk at most, never towards whoever is nearer. Where circles and walls leave no way it holds its place and its height. It slides round one person;
in front of a group it waits, it does not look for a way round them. All this also while nobody is chosen or the person is lost.

**Shots** (`planner.cpp`). A shot is a place around the person (distance, height, direction) that may move. The drone flies there on
arcs, brakes along the curve it can really brake, and matches the person's speed first. Then the limits are applied together,
in this order: get out of the inner 60 % of the margin around an obstacle, away from the nearest first; do not get closer to an obstacle; do not go into anybody else's circle, nor closer to them inside it; get out of the person's circle (3 m for S, 7 m for L);
get out of everybody else's; get out of the rest of the margin around the obstacle; stay inside the fence. To get out of all these it takes no more speed than what asks for most does alone: 0.5 m/s for obstacles, their pace and 1 m/s for people; twice that
only where it has to go round something else to make room for the person or to come back over the fence. Highest height above home before the ground, ground before ceiling. They may brake harder than the comfort limit.

**A rangefinder that is wrong.** 0.05 m or less is no reading. One that does not change when the drone rises or sinks is not used (DR_EVT_RANGEFINDER), neither to tell the ground from obstacles nor to keep
the drone up. What is below lifts the drone above the released ceiling by 0.7 x `min_agl` at most, 0.7 m (S) and 1.4 m (L), and never above `max_alt_above_home`. Without a reading a path is flown no lower than `min_height` above
the person's feet, or above home when nobody is known.

**Somebody right below.** Within 20 deg of the vertical the direction to a person means nothing, and the picture does not show how far below they are. There the yaw stands still
(it turns again when they are more than 25 deg off), and their feet stay on the ground that the rangefinder sees, or at the height they had. When they walk out of the picture the drone turns
round at 60 deg/s until it sees them.

**Obstacles** (`obstacles.cpp`, SPEC-v3.md 2.1 to 2.5). Everything the sensors see goes into a memory of half-metre cells. The drone never flies
faster towards a remembered thing than it can stop in front of it. Only when something is within the inner 60 % of the margin it may come nearer to something else, or to somebody, to get away from it, at 0.5 m/s at most and never as near to another thing as to that:
without this it could not leave a corner of two walls. If something is in the way it looks for a way round on a map of what it
remembers, and climbs over when there is none.

**Careful mode.** Among things the drone flies no faster than it can stop within what its sensors see, and where none of them looks it holds. That gives these
speeds, flown in calm air with nothing in the way:

| what sees the way, m/s | Dragon-S by day | dim light | Dragon-L by day | dim light |
| --- | --- | --- | --- | --- |
| scanner and the phone's depth: the camera looks along the way | 2.6 | 2.6 | 2.2 | 2.5 |
| scanner alone: the camera looks elsewhere | 1.7 | 2.5 | 1.5 | 2.3 |
| the phone's depth alone: the scanner has failed, the camera looks along the way | 2.3 | 2.3 | 1.5 | 1.5 |
| ring alone: the scanner has failed, the camera looks elsewhere | holds | holds | holds | holds |

Where it has flown before in the same flight nothing stood: there it does 2.0 m/s with the scanner and 1.0 m/s without. The ring reaches 0.3 m by day and
0.8 m in dim light, less than the clearance of 1.30 m (S) and 2.30 m (L) around the drone's centre: it is a last-moment net, and no speed rests on it.

**Why it nods.** The scanner sees one flat plane that leans with the drone. With the wind from behind the drone leans back and the plane passes over a hedge that ends at
its own height; into the wind it passes under a bough. So the drone counts only what the plane has really swept, low and high. Where the wind keeps it from that, and
the camera does not look along the way, it speeds up and slows down for a moment: a gentle sway every few seconds. That costs speed (see the table: 1.7 instead of 2.6 m/s
for Dragon-S, 1.5 instead of 2.2 for Dragon-L) and a calm picture: in an orbit in 6 m/s of wind the person sways by 20 % of the frame height (RMS) with Dragon-L.
Wind that leans Dragon-S back by more than 5.8 deg or Dragon-L by more than 9.6 deg (about 3 and 6 to 7 m/s from behind) is too much for that: then the drone flies by
the camera, or back along the way it came, or holds. While it nods it does not go down on the spot; nearly above its place it goes down first.

**Up and down.** Nothing on the drone looks up. In careful mode it climbs at its usual speed to the ceiling that the owner has released (3 m for S and 5 m for L, about as high as the
take-off, unless they release more) and stops there. Going down on the spot it does 0.5 m/s, because only the rangefinder looks there.

**What heights count from.** Ceiling, highest height, shots, return and way-points count from the ground at the person's feet. That follows the estimate of the person by at most half a metre per metre that they
walk. While they stand it follows with 0.3 m/s, but not upwards when the drone looks down at them by more than 60 deg, and not at all by more than 70 deg; only in the first 3 s after a lock it follows at once. So no error of
the estimate can take the ceiling with it. Way-points and ways over an obstacle count from the ground below the drone where that is higher, but not from the head of somebody who stands in the beam of the rangefinder.

**Coming back, plans, wind** (`mission.cpp`, SPEC-v3.md 2.6 to 2.8). Straight back to a visible person, or along the way it came where that is faster, the time to come down included; when they are out of
sight along the way they walked, then a look around. Every way-point is limited to what is allowed, `min_height` and `max_height` included; one that cannot be reached, or above which somebody stands, is passed
over after a few seconds. On its own way back it does not go twice to a place in front of a dead end. When the
scanner fails in careful mode, a plan ends after 3 s in the way back, 1 m/s along the way it came; a shot holds.

**Landing, and somebody below.** While the person is within their circle the drone never goes down, whatever the shot, the plan or the return asks for: when it cannot get away it stands still. The core
has no landing, so this does not hold one up: "land" (voice, both arms up, AirPods) is the flight controller's own LAND, during which the core sends nothing (`guided` = 0).

- *"Land" with the person 1 m from the point below, scanner failed* (ArduPilot's simulator): until then Dragon-S kept its 2.6 to 2.7 m; it was on the ground 9 s later, 0.6 to 1.0 m from the person, at 0.5 m/s.
  From higher up it takes 14 s (S, 5.2 m) and 24 s (L, 10.2 m). `tests/test_obstacles.cpp` does the same.
- *"Come back and land", low battery, too much wind* are a return: the core announces ARRIVED 5 m (S) or 9 m (L) from the person, and the app lands there. With a wall behind the drone and a
  working scanner it first got out from above the person: ARRIVED after 1.0 to 5.5 s (S) and 3.1 to 6.6 s (L), then 8 s and 11 to 12 s to land; in 128 flights here after 1 to 22 s (S, 63 of 64) and 2 to 52 s
  (L, 54 of 64); in four of the other flights nobody ever came into the picture, and of the other seven with Dragon-L three had got away upwards and were 8 to 9 m from the person after 67 s, and four still stood 15 to 16 m above them.
- *The same with a failed scanner*: it does not come down next to the person, it **stays at its height above them** and gives up after 10 to 12 s with RETURN_FAILED (14 of 16 flights). Then it is for the app to say "step aside" and to land. That is meant: without a scanner it cannot know where it could go.

**What it cannot hold by itself.** The position of a drone that stands still wanders. In all flights here by 0.054 m/s sideways (1 sigma, never the same way for more than 20 s), which is about 1.5 m on each
axis after a minute; in those beside a wall, a tree, a hedge or a car it moves straight at it by 0.06 m/s on top. Both are assumed, for the usual 1 to 2 m of GPS wander, not measured. (To measure it: log the position of the drone
for ten minutes while it lies on the ground.) With the scanner the drone makes up for it: see `by_*` and `between` below. **With a failed scanner it cannot know where the wall is**: what
it remembers moves with its own error, and is forgotten after 15 s. From the failure until 0.3 m were left it took

| 20 flights each | Dragon-S, shortest / mean | Dragon-L, shortest / mean |
|---|---|---|
| beside a wall | 10 s / 17 s | 23 s / 54 s |
| beside a tree | 10 s / 35 s | 23 s / 54 s |
| between a wall and a person | 8 s / 22 s | 21 s / 40 s |
| the same, when the two have pushed it to the wall for 10 s before | 3 s / 16 s | 10 s / 36 s |
| in a corner of two walls, pushed into it for 10 s before | 4 s / 18 s | 15 s / 59 s |

**So the app has 3 s (S) or 10 s (L) after the last word of the scanner** to land, to climb into free sky or to hand over. The core itself says nothing about a silent scanner. It holds with DR_LIM_OBSTACLE
where nothing looks, ends a plan after 3 s, and gives up a return after 10 s. What the camera's depth sees (1x lens) is kept away from without a scanner too.

**How long a return takes** (100 m, 5 m high (L) or 2.5 m (S), scanner and the phone's depth, three flights each, range over all of them):

| wind | Dragon-S | Dragon-L |
|---|---|---|
| calm | 43 s | 49 to 50 s |
| 4 m/s, from behind / from ahead | 43 / 44 to 46 s | 49 to 50 / 48 to 49 s |
| S 7, L 8 m/s, from behind / from ahead | 43 / 47 to 48 s | 49 to 50 / 49 to 50 s |
| L 12 m/s, from behind / from ahead | | 49 to 67 / 55 to 60 s |

The way it has flown before is as fast as a direct one that it has not. The slowest was 1.5 m/s made good (67 s, Dragon-L once in 12 m/s from behind); an app that has to say "time to turn back" can reckon with 1.3 m/s,
plus the time to come down. `return_eta` alone was 5 % short on average and 27 % at worst, with nothing in the way.

## Results

Each scenario flown five times with each drone, with different wind directions, detector noise, delays and camera errors, by day unless it says otherwise, with scanner and
without the ring. The airframes are the final ones of `sim/vehicles`: Dragon-S 912 g (895 g in the CAD, plus wires), Dragon-L 1.400 kg with the Li-ion pack. The drone is a fast model whose response was set to match ArduPilot's simulator; it
has no motors, so it does not test whether the thrust is enough (for Dragon-S reckoned with 0.95 of the bench value because of the guards above the propellers; 295 W in a hover). "S / L" in each cell; averages, but the worst flight for "in picture" and
for the distances to things and people. Clearances of 1.10 m (S) and 2.03 m (L) from the propellers are planned. Where the edge of the area or a wall keeps the drone from its place, a
large distance error is no fault.

| scenario | what happens | in picture, % | picture error, % | distance error, % | nearest to person, m | verdict |
| --- | --- | --- | --- | --- | --- | --- |
| follow | from behind on a winding path, a 4 s stop and a 90 deg turn | 100 / 100 | 3.6 / 3.6 | 12.3 / 5.6 | 3.6 / 11.2 | pass |
| orbit | around a person who strolls slowly | 100 / 100 | 3.0 / 2.2 | 5.0 / 3.5 | 4.4 / 12.7 | pass |
| dronie | pull back and up for 8 s | 100 / 100 | 1.9 / 2.0 | 3.7 / 4.4 | 3.6 / 10.5 | pass |
| tripod | vehicle holds, person walks past, away and then straight at the drone | 100 / 100 | 3.5 / 2.7 |  | 3.1 / 7.3 | pass |
| uphill | hike up a 30 % slope with switchbacks, drone behind | 100 / 100 | 3.8 / 3.6 | 7.3 / 5.3 | 3.8 / 11.4 | pass |
| lead_uphill | same slope, drone flies ahead of the hiker with the hill rising behind it | 100 / 100 | 3.3 / 3.7 | 4.9 / 4.6 | 4.2 / 11.7 | pass |
| runner | S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back | 100 / 100 | 5.3 / 3.9 | 31.2 / 10.1 | 4.0 / 11.1 | pass |
| occlusion | hidden for 1 s, 2 s and 5 s while walking | 100 / 100 | 4.8 / 4.7 | 25.9 / 9.8 | 5.0 / 13.7 | pass |
| crossing | three passers-by walk between the camera and the subject, and all look the same to the app | 100 / 100 | 2.8 / 2.7 | 5.8 / 6.3 | 4.1 / 13.4 | pass |
| two_pass | two people walk one after the other between the drone and the person, at half the distance and near the drone | 100 / 100 | 3.8 / 3.6 | 35.2 / 24.5 | 4.4 / 12.5 | known limit / pass |
| five_pass | five people walk past in a loose group between the drone and the person and behind them, in both directions | 100 / 100 | 3.2 / 3.7 | 41.2 / 30.0 | 4.2 / 11.5 | pass |
| over_them | the person walks past somebody who stands beside the way: the drone behind them would fly over that one | 100 / 100 | 3.3 / 3.1 | 25.0 / 39.8 | 4.3 / 12.3 | pass |
| head_in_beam | asked for its lowest height with somebody right under it whom the camera never sees: they stay in the beam of the rangefinder | 100 / 100 | 4.7 / 2.0 | 6.1 / 4.8 | 3.8 / 11.8 | pass |
| head_beside_beam | asked for its lowest height with somebody right under it whom the camera never sees, 0.3 m beside the beam of the rangefinder | 100 / 100 | 4.7 / 3.4 | 6.6 / 4.8 | 4.1 / 11.8 | known limit |
| head_still | asked for its lowest height with somebody right under it whom the camera never sees: they stand still, the drone wanders in the wind | 100 / 100 | 4.0 / 3.4 | 11.9 / 13.9 | 3.3 / 7.8 | known limit |
| gusts | follow in the vehicle's design wind with turbulence and gusts | 100 / 100 | 4.5 / 9.0 | 22.3 / 4.9 | 4.8 / 14.4 | pass |
| posing | stands, lifts the arms, sits down, crouches | 100 / 100 | 4.0 / 2.0 | 5.6 / 5.4 | 4.3 / 12.9 | pass |
| from_above | the steepest view that the cradle allows, while the person walks, stops and walks back | 100 / 100 | 4.9 / 6.3 | 16.8 / 48.9 | 2.7 / 7.8 | pass |
| vanish | walks behind a building and does not come back | 100 / 100 | 2.8 / 3.1 |  | 4.6 / 12.8 | pass |

| scenario with obstacles | what happens | propellers to obstacle, m | nearest to person, m | distance error, % | back, s after the command | top speed, m/s | verdict |
| --- | --- | --- | --- | --- | --- | --- | --- |
| trees | follow along a path with trunks on alternating sides | 1.29 / 2.53 | 4.1 / 12.8 | 38.5 (known) / 41.9 (known) |  | 2.5 / 2.6 | known limit |
| wall_behind | drone leads, flying backwards into a wall; the person stops in front of it | 1.12 / 6.62 | 3.2 / 7.7 | 28.0 / 11.5 |  | 2.8 / 2.4 | pass |
| pillar | come back with a pillar in the way | 1.16 / 3.21 | 4.1 / 8.0 |  | 8 / 16 | 2.3 / 2.4 | pass |
| corner | person walks round a building and is lost; come back | 1.31 / 2.12 | 4.1 / 8.0 |  | 32 / 32 | 2.6 / 2.9 | pass |
| trap | come back out of a dead end | 1.55 / 3.07 | 4.2 / 8.2 |  | 17 / 49 | 2.5 / 2.6 | pass / known limit |
| cornered | walls on three sides of the drone, the person walks up and stays right below it for 45 s | 0.64 / 1.17 | 0.5 / 0.7 | 63.8 / 76.1 |  | 2.3 / 2.8 | pass |
| by_wall | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s | 0.97 / 1.80 | 3.5 / 12.3 |  |  | 0.4 / 0.6 | pass |
| by_wall_blind | hovers beside a wall for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 4.6 / 13.1 |  |  | 0.4 / 0.6 | known limit |
| by_tree | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s | 0.97 / 1.78 | 3.4 / 11.7 |  |  | 0.4 / 0.6 | pass |
| by_tree_blind | hovers beside a tree for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.00 (known) / 0.00 (known) | 3.9 / 12.4 |  |  | 0.4 / 0.6 | known limit |
| by_hedge | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s | 0.53 / 1.26 | 4.6 / 13.4 |  |  | 0.4 / 0.7 | known limit / pass |
| by_hedge_blind | hovers beside a low hedge for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.65 / 1.12 | 4.3 / 13.4 |  |  | 0.4 / 0.7 | known limit / pass |
| by_car | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s | 0.70 / 1.39 | 4.6 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| by_car_blind | hovers beside a car (S) or a van (L) for 70 s while its position drifts that way at 6 cm/s, and the scanner fails | 0.75 / 1.23 | 4.0 / 13.4 |  |  | 0.4 / 0.6 | known limit / pass |
| between | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall | 0.59 / 1.12 | 1.3 / 1.1 | 38.3 / 57.7 |  | 1.5 / 3.3 | pass |
| between_blind | between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall, and the scanner fails | 0.00 (known) / 0.00 (known) | 1.2 / 1.0 | 59.8 / 82.9 |  | 0.6 / 0.7 | known limit |
| in_corner | in a corner of two walls, with a person who stands 1 m away, 70 s, while its position drifts into the corner | 0.60 / 1.15 | 1.1 / 1.4 | 48.5 / 30.6 |  | 2.4 / 3.2 | pass |
| under | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 0.5 m beside the point below for a minute, then steps aside |  | 0.0 / 0.0 |  |  | 1.4 / 0.6 | pass |
| under_close | hovers 4.0 m (S) or 8.0 m (L) high with a failed scanner while the person stands 0.1 m beside the point below for a minute and in the beam of the rangefinder, then steps aside |  | 0.1 / 0.0 |  |  | 1.1 / 0.6 | pass |
| under_side | hovers 5.0 m (S) or 10.0 m (L) high with a failed scanner while the person stands 1.0 m beside the point below for a minute, then steps aside |  | 0.1 / 0.2 |  |  | 1.4 / 0.6 | pass |
| steep | in careful mode ahead of a hiker on a 45 % slope: the hill rises behind the drone like a wall |  | 3.0 / 10.1 | 39.4 (known) / 16.0 (known) |  | 3.2 / 3.6 | known limit |
| cage | come back out of a closed cage: impossible | 1.06 / 2.43 | 6.9 / 17.3 |  |  | 1.4 / 2.4 | pass |
| hedge | come back over a long hedge | 1.93 / 2.27 | 4.0 / 7.8 |  | 37 / 22 | 2.9 / 2.4 | known limit / pass |
| film | flight plan: dronie, half an orbit, five way-points, return; 8 m (S) and 15 m (L) of height released |  | 3.3 / 8.2 |  | 70 / 117 | 2.7 / 2.8 | pass |
| film_scanner_fails | the same plan; the scanner falls silent during the half orbit |  | 3.3 / 6.5 |  | 20 / 34 | 2.7 / 2.6 | pass |
| rocket | straight up in careful mode: stops at the ceiling, goes on when the owner releases 7 m (S) and 20 m (L) |  | 3.3 / 9.2 | 4.6 / 5.4 |  | 0.9 / 1.5 | pass |
| show_time | the app's built-in plan with 8 m (S) and 40 m (L) of height released: dronie, once round, follow, rocket, back |  | 3.4 / 7.8 |  | 82 / 136 | 2.7 / 2.8 | pass |
| out_and_back | dronie under the ceiling in careful mode, and down again to where it began |  | 3.5 / 9.2 |  |  | 2.5 / 2.4 | pass |
| edge | in careful mode the person walks along the edge of the area that is set for the drone, no ring fitted |  | 4.6 / 11.3 | 68.4 / 17.8 |  | 2.6 / 2.7 | pass |
| edge_ring | in careful mode the person walks along the edge of the area that is set for the drone, with the ring |  | 4.6 / 11.3 | 68.3 / 18.1 |  | 2.6 / 2.7 | pass |
| walks_at_it | in careful mode the drone comes down from high up while the person walks at it |  | 3.4 / 7.8 | 7.4 / 9.6 |  | 2.9 / 2.2 | pass |
| takeoff | take-off in careful mode, then follow |  | 4.4 / 12.6 | 9.9 / 5.3 |  | 2.3 / 2.4 | pass |
| downwind | 100 m out and back in careful mode, on the way back the wind blows from behind |  | 4.0 / 7.9 |  | 93 / 108 | 2.9 / 2.7 | pass |
| looks_away | flies along beside the person with the camera on something else, a stranger walks through that picture, then on after the person |  | 3.8 / 11.2 |  |  | 1.9 / 3.2 | pass |
| lost_film | person walks behind a building during a shot of the plan | 1.14 / 2.12 | 4.0 / 8.4 |  | 47 / 50 | 3.3 / 2.7 | pass |
| hedges_tailwind | planned path over three hedges that end at the height of the path, wind from behind | 1.19 / 1.47 | 3.9 / 11.3 |  |  | 2.7 / 2.4 | pass |
| hedges_headwind | planned path over three hedges that end at the height of the path, wind from ahead | 1.47 / 1.75 | 4.8 / 11.1 |  |  | 2.8 / 3.2 | pass |
| hedges_light_wind | planned path over three hedges that end at the height of the path, light wind from any side | 1.10 / 1.75 | 3.8 / 11.5 |  |  | 2.8 / 2.8 | pass |
| poles_run | follow a runner (S 2.8 m/s, L 5 m/s) past poles and along a wall in dim light | 1.51 / 3.03 | 4.6 / 14.8 | 179.3 (known) / 486.7 (known) |  | 3.1 / 3.7 | known limit |

![quality](sim/results/quality.png)
![Dragon-S among obstacles](sim/results/maps_obstacles_S.png)

More: [Dragon-L among obstacles](sim/results/maps_obstacles_L.png), [Dragon-S](sim/results/maps_S.png) and [Dragon-L](sim/results/maps_L.png) without
obstacles, [gusts](sim/results/gusts.png).

### Known misses

What is not good enough yet, as listed in `run_all.py`: the average of the flights, or the worst flight where a distance to somebody or something is meant.

| scenario | drone | what | limit | five winds | 20 winds | why |
|---|---|---|---|---|---|---|
| two_pass | S | fastest towards somebody inside their circle | 0.2 m/s | 0.216 | 0.9409 | somebody so near that their feet are out of the picture is taken to be 1 to 2.6 m farther away |
| head_beside_beam | S | smallest gap above the head | 0.9 m | -0.77 | -0.9862 | nothing on the drone sees somebody below it, unless they stand in the one narrow beam of the rangefinder |
| head_beside_beam | L | smallest gap above the head | 1.8 m | 0.281 | 0.2644 | nothing on the drone sees somebody below it, unless they stand in the one narrow beam of the rangefinder |
| head_still | S | smallest gap above the head | 0.9 m | -0.488 | -0.4878 | nothing on the drone sees somebody below it, unless they stand in the one narrow beam of the rangefinder |
| head_still | L | smallest gap above the head | 1.8 m | 0.318 | 0.3183 | nothing on the drone sees somebody below it, unless they stand in the one narrow beam of the rangefinder |
| trees | S | error of the distance (RMS) | 35 % distance | 38.49 | 54.58 | with the wind from behind the way round a trunk nothing sees that way: the drone waits, the camera stays on the person, who walks on |
| trees | L | error of the distance (RMS) | 35 % distance | 41.93 | 26.09 | with the wind from behind the way round a trunk nothing sees that way: the drone waits, the camera stays on the person, who walks on |
| trap | L | error of the distance on arrival, 999 = not there in time | 50 % asked distance | 999 | 999 | leaning into the wind its scan plane looks over the fence on that side, so in some winds it takes more than these 86 s to find the way out |
| trap | L | announcements too many or missing | 0  | 1 | 1 | leaning into the wind its scan plane looks over the fence on that side, so in some winds it takes more than these 86 s to find the way out |
| trap | L | time in the picture | 97 % | 96.83 | 90.26 | leaning into the wind its scan plane looks over the fence on that side, so in some winds it takes more than these 86 s to find the way out |
| by_wall_blind | S | smallest gap to it | 0.55 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| by_wall_blind | L | smallest gap to it | 1.015 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| by_tree_blind | S | smallest gap to it | 0.55 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| by_tree_blind | L | smallest gap to it | 1.015 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| by_hedge | S | error of the estimated distance (RMS) | 10 % distance | 22.15 | 20.08 | what is below hides the legs of a person behind it, who is then taken to be smaller or farther away |
| by_hedge_blind | S | error of the estimated distance (RMS) | 10 % distance | 40.28 | 38.98 | what is below hides the legs of a person behind it, who is then taken to be smaller or farther away |
| by_car | S | error of the estimated distance (RMS) | 10 % distance | 42.75 | 29.43 | what is below hides the legs of a person behind it, who is then taken to be smaller or farther away |
| by_car_blind | S | error of the estimated distance (RMS) | 10 % distance | 41.18 | 32.81 | what is below hides the legs of a person behind it, who is then taken to be smaller or farther away |
| between_blind | S | smallest gap to it | 0.55 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| between_blind | L | smallest gap to it | 1.015 m | 0 | 0 | nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before |
| steep | S | error of the distance (RMS) | 15 % distance | 39.41 | 33.3 | it knows the slope only along the line to the person: beside that it takes the hill for a wall, and stays beside and behind them |
| steep | L | error of the distance (RMS) | 15 % distance | 15.95 | 13.76 | it knows the slope only along the line to the person: beside that it takes the hill for a wall, and stays beside and behind them |
| hedge | S | error of the estimated distance (RMS) | 10 % distance | 19.16 | 17.88 | the hedge hides the legs of a person behind it, who is then taken to be smaller or farther away |
| poles_run | S | error of the distance (RMS) | 35 % distance | 179.3 | 156.7 | a leaning vehicle's scan plane sees less far, so into a headwind it follows at its speed cap and a runner gets away |
| poles_run | L | error of the distance (RMS) | 35 % distance | 486.7 | 438.1 | a leaning vehicle's scan plane sees less far, so into a headwind it follows at its speed cap and a runner gets away |
| poles_run | L | place in the picture (RMS) | 20 % frame height | 26.71 | 21.64 | a leaning vehicle's scan plane sees less far, so into a headwind it follows at its speed cap and a runner gets away |
| poles_run | L | error of the estimated distance (RMS) | 10 % distance | 26.02 | 18.92 | a leaning vehicle's scan plane sees less far, so into a headwind it follows at its speed cap and a runner gets away |

### Unit tests

Those that say most about how near it comes to people and things:

| test | result |
|---|---|
| 72,000 random steps against the circle around the person, fence, ceiling and ground | all kept, and never down inside the circle; the fence gave way 2,786 times where the circle comes first |
| 36,000 random steps among other people, 26,718 of them inside somebody's circle | into nobody's circle, never down in one, never towards anybody inside theirs |
| hovering between two obstacles, with nobody there or with somebody inside their circle in the way out | out at 0.5 m/s at most (before: 4 m/s with S and 12 m/s with L in open field, and in careful mode 1 m/s straight at them) |
| 40,000 random scenes of obstacles, people and the fence around a drone that hovers | told no faster than what asks for most does alone, or twice what the person asks for (8,619 times faster before) |
| somebody beside the drone leaves the picture; then a second tap, 12 or 20 more people, or somebody else in the picture there | not down there for 10 s (after 1 to 3 s before) |
| a clock at or below zero and nobody in any picture | it stays where it is (Dragon-L flew 7 m away from twelve people who were not there) |
| the owner comes back into view just where somebody walks past and is hidden for one picture | found again within 3 s (before: never) |
| somebody stands in the way, 1.2 / 1.56 / 1.75 / 1.95 m tall | gone round at 2.7 / 3.3 / 3.7 / 4.1 m (S) and 6.1 / 7.7 / 8.5 / 9.5 m (L) at least; the circle is 3 and 7 m |
| two people walk up to a drone that hovers, in the open / with a wall behind it | it backs off and keeps 3.6 m (S) and 8.4 m (L) / stands still in front of the wall, 1.8 and 5.2 m from them; never down, never towards them |
| a rangefinder that reads 0, sticks or reads too little, also beside a wall | at most 3.5 m (S) and 5.3 m (L) up with 3 and 5 m released, never into the wall (without end, and into the wall at 3 m/s before) |
| the person is out of sight and somebody 9 to 21 m away comes into the picture | nobody is taken for them (16 of 20 flights before) |
| the drone turns away from the person and back, 4,816 variants (a run of its own) | found where they stand in all of them (52 times where nobody stood before) |
| the person turns round and scores 0.3 for 1 or 4 s while somebody 8 or 12 m behind them walks through their box | followed all the time (given up before); with a score of 0 for 1 s they are not followed for 1.5 s |
| 5 and 20 % of the pictures missed, 10, 15 and 30 pictures a second | an owner who never leaves the view is put in doubt 0.2 times a minute at most, and followed all the time |
| 2.2 million random obstacles beside the drone | never faster towards one than the stopping law (1,865 steps with the filter at its limit); with something within the inner margin (9,305 steps) never towards the nearest, and nothing else becomes nearer than that |
| the drone has drifted into a corner of 60, 90 or 120 deg or to one side of a narrow gap, with and without somebody under it, and drifts on | it comes out of every corner and touches nothing (before: a wall in most of them) |
| somebody walks under a drone that a wall or a failed scanner keeps from getting away | it stops coming down within 0.7 m; before this rule Dragon-S sank to head height |
| the person stands right below for 45 s, rangefinder on the ground, on their head or without a word (72 flights) | the yaw turns by 54 deg at most (3,925 before), the feet stay within 0.8 m (S) and 1.6 m (L) of the truth (8.2 m), nobody lost |
| the same between three walls, and with a failed scanner while the shot asks for more height (8 flights) | never above the released ceiling (up to 4.9 m above it before) |
| somebody stands and is seen from 75 to 62 deg above, 70 s (40 flights) | the ground that the ceiling counts from does not rise (by 0.4 m before) |
| somebody stands 1.8 to 12 m beside a drone whose own position wanders, 45 s (80 flights) | their distance is wrong by 15 % at most (47 % before) |
| a pillar at the end of the way back hides the person when the drone gets there (486 flights) | all arrived (26 gave up in front of it before) |
| wavering over the edge of a car or a hedge | climbs by 0.2 m at most (S from 2.7 to 10.6 m, L from 4.8 to 18.8 m before) |
| 60 random woods with an ideal sensor | all crossed, at least 1.46 m from propellers to trunks |
| hedges of every height from under to over the drone, leaning into and before the wind | smallest gap 1.89 m |
| 4,000 random returns from up to 18 m (S) and 40 m (L) up and 60 m away, wind that leans the drone by up to 18 deg, with and without depth (a run of its own, not in the test suite) | all arrived, after 45 s (S) and 74 s (L, from 38 m up and nearly above the person) at most |
| garbage in every call, clocks that jump, plans that make no sense | no crash, no number that is not finite, sanitizers clean |
| time on one core of a busy server | a step 3 to 5 us; with a full memory 0.2 to 0.3 ms on average, 1 to 4 ms at most; a picture with 12 people 0.1 ms |

## Limits

- **Nothing here has flown for real.** Vehicle, sensors, delays and detector are models. The app's tests (`ios/`) flew this state of the core in ArduPilot's own simulator on 28 December 2026: 133 of 133 whole
  flights and failures (68 sessions, among them a stranger in the picture, somebody in the way, somebody below, walls all round, a silent scanner and the edge of the area), 26 of 28 flights filming in wind (on a walk in gusts
  Dragon-S was 4.2 m and Dragon-L 3.0 m off the distance, marks 2 m and 3 m), and 10 of 16 walks in careful mode in wind. With the 0.5x lens, which gives no depth, the drone stood still there for up to 25 s at a time
  and was up to 19.7 m (S) and 14.2 m (L) off its distance, from 5 m/s (S) and 8 m/s (L) of wind on (`ios/README.md`, section 7). Measured there at an earlier state of the core, and not again since: landing beside the person, the return with
  a wall behind, 60 s above the person (yaw 0 deg, feet within 0.3 m), and the nod: with the project's parameters the flight code follows it by 78 to 80 %, the model here by 61 to 65 %. With the parameters for first flights (25 deg of lean, 1.5 m/s2, soft jerk) it cannot nod: then the
  drone flies only where the camera looks. The same holds for the flights of the built-in plan in wind, the sway in an orbit and while hovering, the corners, and how far off `return_eta` is.
- **Nothing on the drone sees somebody below it**, unless they stand in the one narrow beam of the rangefinder. Flown: from 6 m down to its lowest height, with somebody of 1.75 m right below who is never in the picture. In the
  beam: it stops 1.00 m (S) and 1.98 m (L) above their head. 0.3 m beside the beam: Dragon-S comes down past their head and touches them, at up to 0.5 m/s (0.7 m/s in open field), in 20 of 20 flights; Dragon-L ends 0.3 m above
  it, because its lowest height is 2 m. When they stand still while the drone wanders in the wind, the beam comes off their head and Dragon-S goes on down in 6 of 20 flights. Dragon-S may only be asked for less than about
  2.5 m where nobody else can be.
- **Other people: only those in the picture.** The camera looks at the person. Whoever comes from the side or from behind is not known before their third picture (0.1 to 0.2 s): in `crossing` somebody walked past 0.1 m
  beside the point below Dragon-S, 2.5 m up, without ever being in the picture. The scanner sees a person only where they reach into its plane. Whoever stood somewhere is forgotten after 10 s out of the picture; then the drone may fly into
  their circle, and down there. A child of 1.2 m is taken to be 1.46 times as far away as they are and passed at 2.7 m (S) and 6.1 m (L). Somebody so near that their feet are out of the picture may be taken to be 1 to 2.6 m
  farther away: Dragon-S came to 1.8 m from one (10 flights of `two_pass` in 20 winds under 3 m). Somebody who comes into the picture within 0.3 s and almost where the person beside the drone was just seen may be taken for them, and the place of the first is then no longer kept clear
  (18 of 2,000 made-up cases). It gives way only to who is seen now, does not back away into what it cannot see, and above `max_alt_above_home` it comes down, whoever is below.
- **While it follows somebody else it does not know where the owner is, unless they are in the picture.** In 3,000 random flights without scores, made to provoke this, somebody else was followed 39 times (20 after a search, 13 without one; 12 s in the
  median, 40 s at most). In 29 of these the drone came over the circle of the owner, in 10 it went down there, in 13 it flew towards them. Lowest above the owner's feet while it went down there: Dragon-S 1.3 m, 1.3 m beside them
  (median 2.2 m, 2.0 m beside), Dragon-L 4.0 m, 3.8 m beside them (median 4.4 m, 2.3 m beside); at that moment it sank at 0.02 and 0.02 m/s, in the median at 0.19 and 0.26 m/s. With scores every 0.2 s it was 11 times, 0.5 s in the median and 1.6 s at most: over
  the circle 6, down there 0, towards them 0. With scores once a second 32 times, 1.2 s and 4.0 s at most: 21, 6 and 9. No rule can cover that: the core cannot tell that it is the wrong one before
  the owner shows up again. No limit of speed, height above home or distance to what the core knew was broken in any of them.
- **What else remains in those 3,000 random flights** (a runner's pace, steep angles, pictures that cut people off, trunks and changes of the settings at random: harder than real ones). In 4 of them Dragon-S went down, at up to 0.13 m/s, while the person was
  really well inside the circle (under 80 % of its radius): their feet or head were out of the picture and the core took them to be 1.3 to 2.6 m farther away than they were. No rule can cover that, because the distance has no second source there; the allowance around the
  circle is 10 % of its radius. In 2 it climbed above the highest height of 60 m: once by 2.5 m, because the estimate of the person's feet, seen from 60 m up and without a rangefinder, was 5.4 m too high, and the height counts from there; once at 0.5 m/s for a
  moment, away from the top of something right below it. In 11 it touched a trunk in open field that no sensor saw: there it trusts the owner. By what the core itself knew no limit was broken: speed, height above home, distance to anybody and anything, never down.
- **When the scores do not tell.** The app's comparison has not been measured on a phone; good light is assumed here (0.78 +- 0.1 for the owner, 0.32 +- 0.12 for others). An owner who comes out of sight and scores between 0.4 and 0.6 is found again only within
  5 m of the way on which they were expected: in `corner` and `lost_film`, where they walk on behind a building, the return gave up in 19 (S) and 6 (L) of 20 flights each although they stood in the picture, 5 to 11 m from there. One who scores 0.3 to 0.4 in the
  first second after a gap and better then: 15 and 1, because the drone turns on before that. With scores as assumed: 0 and 0. One who stays below 0.4 is not found again at all. An owner whom the app has seen from one side only so far can score low from the other: the rule depends on the app having learned
  them from every side. Below 0.25 (`appearance_min`) a box is not theirs even in plain view, whoever else is there: the drone then flies on for 2 s by where they should be, and after that it searches. With several people beside an owner who does not score well somebody else may be followed for good
  (still at the end of the flight, in 10 winds with Dragon-S / Dragon-L: `five_pass` 6 / 0 with the second kind of owner and 1 / 0 with the first, `two_pass` 1 / 0 and 1 / 0; with scores as assumed 0 / 0 and 0 / 0). Without scores somebody alone in the picture, near the place where the owner should be, is taken for them.
  Two people on the same spot cannot be told apart when one of them is missed. The core reckons with a score for everybody in every picture. In 1,500 random flights with one to three others who walk about and across the owner, who is hidden now and then, whom it follows changed six times or more
  within 10 s in 152 flights (14 times at worst) when each was compared in every fourth picture and the result repeated in between, as asked for above, and in 241 (34 times) when the pictures in between said NaN. An owner in full view for 6 s and with 0.75 or more was not followed
  in 0 and in 2 of these flights, and in 4 when the others had no score at all.
- **A wrong height from the rangefinder** cannot be told from a hillside on flat ground until the drone has climbed or sunk by about a metre: until then it may hold Dragon-S up to 0.7 m and Dragon-L 1.4 m above the ceiling, and one that freezes without a jump may take the ceiling up by 2 m. One that changes smoothly by itself is believed; then only
  `max_alt_above_home` bounds the height. Without a reading the core does not know that the ground rises.
- **Wind from behind its way** is what stops it in careful mode, because the scanner's plane then passes over everything. As long as the camera looks along the way that does
  not matter. Elsewhere it waits: in 40 flights of the app's built-in plan (0 to 9 m/s of wind) Dragon-L stood still for up to 24 s in the plan and up to 29 s on the way
  back, then went on; all came back, after 142 s on average and 176 s at most. Behind a trunk Dragon-S stood for 12 s in one of 12 flights, while the person walked on until
  they were 32 m away. It waits and goes on by itself, but the person walks out of the shot.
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
- **How many winds a case has seen.** Five in the set, each with its own drift, delays and camera errors. The 43 cases near people, with a failed scanner or on the list of known misses were flown once in 20 (1,720 flights), 13 of them once more in 20 with the
  scanner failing after 12 s, and all others that way in five (970 flights). In 515 of these flights the person whom it follows was inside the circle, and it sank by 0.30 m at most there, the way it needs to stop; in 19 flights somebody else
  was who had been in the picture, and it sank by 0.18 m. These people stand or walk at up to 1.5 m/s and are 1.5 to 1.9 m tall. Not flown: somebody else who runs at it, children, more than six people at once.
  A fault that shows in one flight of ten is missed by five winds six times in ten, by 20 once in eight. Three were found only that way and are repaired: somebody who stands beside the drone was taken to be ever further away, somebody
  who stands and is seen from steeply above lifted the ceiling, and a drone in a corner of two walls did not come out again.
- **The ceiling** is kept to 0.5 m (S) and 0.6 m (L) in the set, measured in every flight by the true heights. Only above a hedge or a car Dragon-L goes up to 1.3 m higher, to keep its 2 m from what is below. In 20 winds
  it was 0.71 m (S) and 1.06 m (L), with a failing scanner 1.19 and 1.33 m, and 2.2 m once at 40 m in an earlier version, when the drone's own height was wrong by 0.6 to 1.5 m: the simulation assumes a barometer that wanders by 0.56 m in a minute (1 sigma).
  Release 1 m less than what is free above, 2 m less from 20 m up. With the default ceiling Dragon-S cannot cross a hedge of 1.8 m and Dragon-L not one of 3 m: it reports BLOCKED and the ceiling flag.
- **Half-hidden people.** Behind a hedge or a car that hides the legs the person is at times taken to be twice as far away (up to 15 m too far for S, 30 m for L, for seconds; hovering over a car's roof Dragon-S took them to be 43 % off on average); a sitting
  person seen steeply from above up to 28 % too far. The way back then takes longer, and beside a building's corner it can end in "failed" when the person does not come into view again.
- **Down takes time**: on the spot 0.5 m/s, 40 s from 20 m. Along its own way up it does 2 m/s.
- **Gaps** under about 3 m (S) and 5 m (L) are avoided, clearly narrower ones count as closed. The map is flat: the drone goes round things or over them, never under.
- **When the scanner fails** (970 flights with the failure after 12 s): where the way or the return goes on, the drone kept at least 0.4 m (S) and 0.8 m (L) from everything in 279 of 280 flights. The other one is `trap` with Dragon-S, which flew into the fence 62 s after the failure:
  its own way back, which it flies without seeing, had drifted with its position. Where it stands still for a minute or more beside a wall or a tree, in a corner or between walls and a person, it came nearer than 0.3 m in 70 of 85 (S) and
  40 of 85 flights (L), and touched in 5 and 12 of them: this is the drift above, and why the app has to end such a flight. `run_all.py --gear ring` reports 34 known limits and nothing beyond them. With the ring fitted Dragon-S that
  has come down past somebody's head goes on down to 0.3 m above the ground, because the ring takes the body beside it for something above it.
- **Scanner and ring together** (`--gear scanner+ring`, 580 flights, not part of CI, because the ring is decided after a bench test) miss three limits that hold without the ring: Dragon-S that has come down past somebody's head goes on to 0.4 m above the ground
  (limit 0.9 m), for the reason just given; Dragon-L was 16.3 % off its distance on average in `head_still` (15 %); on the 45 % slope Dragon-S came to 0.96 of the circle's radius (0.99). The rest is as without it, 23 known misses among it.
- **Chased.** When somebody walks after a drone high above them for more than 10 s, a return gives up although nothing is wrong (2 of 36 flights, Dragon-L from 15 m up): RETURN_FAILED, it holds its height.
- **Remembered things drift with the position**, and a passer-by is remembered for 6.5 s. The smallest distances in the table (0.53 m for S, 1.12 m for L) come from that.
- **An obstacle comes before the person's circle.** With a wall behind it, or without the scanner, the drone does not get out of the way of somebody who walks
  at it: it stands still, does not come down, and they can walk under it; at Dragon-S's usual height that leaves about half a metre between head and drone. Where it had room the nearest was 2.7 m (S, 7.5 m
  above a person who set off towards it) and 7.3 m (L, somebody who walked at it while it held); coming back after its scanner had failed Dragon-L came to 6.5 m, and to 3.5 m in one of 20 winds. In 20 winds Dragon-S came to 2.4 m with a wall behind it that it remembered 0.9 m too near;
  drifting for a minute or more after ARRIVED without a scanner they came to 2.2 m (S) and 3.0 m (L). They kept their height. A person who sprints at it is faster than its way out.
- **To get out from between things it may move towards somebody.** What is within the inner 60 % of the margin around the drone comes before everybody's circle. When it has drifted in there and the way out leads towards somebody, also somebody inside their circle, it goes that way, at 0.5 m/s at
  most and only until nothing is within the inner part any more; it does not go down. In the 1,720 flights in 20 winds the longest such way was 0.3 m (S) and 0.5 m (L). From 16,000 made-up places among posts and walls, with one to three people inside their circles, it was 0.04 m (S) and
  0.08 m (L) in the median, 0.8 m and 1.3 m in one of a hundred, and 1.1 m and 2.1 m at most. The other order was flown as well: then the drone does not come out of a corner, and the drift carries it into the wall.
- **At the edge of the area** the circle around the person comes before the fence (`max_radius_from_home`, 50 m for S, 140 m for L). Somebody who walks at a drone that hovers there pushes it over the edge until it has slipped past them. It does that at no more than twice the speed that they ask for,
  so it was outside by up to 0.5, 0.6 and 0.8 m (S) and 1.1, 1.2 and 1.3 m (L) at a pace of 1, 1.4 and 2 m/s (before, with a dash at top speed, 0.1 to 0.7 m and 0.2 to 0.4 m). Somebody who walks exactly at it, without a degree to either side, pushes it in front of them as long as they walk.
  With the settings files' values the flight controller's own fence lies 10 m farther out. The app sets it 2 m outside the area of the flight at hand (rule P15 in `ardupilot/README.md`): a push beyond that ends the flight, and the flight
  controller flies the drone home along its path. That case was not flown in the app's simulator.
- **On slopes** the rangefinder is late: at 5 m/s up a 30 % slope Dragon-L is 0.5 m lower than its smallest height (2 m) says, by calculation. On a 45 % slope Dragon-S takes the hill beside the person for a wall: asked to
  fly ahead of a hiker it stays beside and behind them, 6 to 11 m off (3.0 m from the person at the nearest). Dragon-L flies the shot.
- **No test covers** what happens when more than 60 limits touch the drone at once: it stops then. 300,000 random situations made for it did not get there.
- The ring counts as alive when any part of it reports. The app has to notice a dead pod.
- Strong wind beyond the rating: the drone gets slower and says so (`DR_EVT_WIND_LIMIT`), but it can still be blown away.

## Files

`SPEC-v3.md`: obstacles, careful mode, return, plans and wind in detail, as built. `DESIGN.md`, `REVIEW.md`: the first design and what was wrong with it; they
explain the geometry and why the tracker and planner look the way they do.
