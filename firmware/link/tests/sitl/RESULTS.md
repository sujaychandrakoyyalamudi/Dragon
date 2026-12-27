# Flights in the simulator

The bridge's real code (`core/`, as a library) between the real ArduCopter 4.7.3 in its simulator (SITL, commit
d9c5097) and a simulated phone. Every byte passes through the bridge as on the drone: telemetry, commands, the
heartbeats of system 255, the packets of a simulated scanner, and the 8 x 8 pictures of seven simulated sensors.

Flown on 27 December 2026 with the flight-controller settings of that evening (`ardupilot/params`, each drone's
standard pack; `results.json` lists all that matter here) and the sensor positions of the frames as they are drawn
now (`layouts/`), the four corner boards turned by 45 degrees. These flights last longer than one of Dragon-S's
packs, so the simulated pack holds ten times the charge (`BENCH_PACK` in `rig.py`); what the battery settings do is
tested with the real pack in `ardupilot/tests`.

**All 96 checks passed.** In short:

- **The scanner alone, the standard outfit, stops both drones** in front of a wall at the set margin: from up to
  6 m/s if it sees the wall from 10 m, from up to 4 m/s if it sees it from 6 m. A post 10 cm thick is as good as a wall.
- **The ring alone stops them from no more than 1 m/s in dim light and 0.3 m/s by day**, with a few centimetres to
  spare.
- **The turned corner boards do what they are for:** a post 10 cm thick between two sensors is seen. With the boards
  as they were, 8 of 12 cases ended with a hit.
- The flight controller notices a lost phone after 3.1 s although the bridge goes on talking.
- It refuses to arm without working obstacle sensors. **In flight it does not react when the scanner falls silent**;
  the app has to.
- A position target behind a tree is flown straight into the tree.

## Run it again

```
sim/setup_ardupilot.sh                                      # once: builds the simulator
cmake -S firmware/link -B ~/build-link/host && cmake --build ~/build-link/host -j
cd firmware/link/tests/sitl
export DRAGON_LINK_LIB=~/build-link/host/libdragon_link.so
python run_tests.py                 # everything, about an hour and a half; writes results.json and the tables below
python run_tests.py lidar_stop      # one test; --list shows their names, --report only rewrites the tables
```

Needs pymavlink, numpy and pyyaml. One simulator runs at a time (instance 60), at three times real speed. `results.json`
has the details of every run and all settings used.

## How far to trust the numbers

- **Distances** are from the drone's centre to the obstacle. The body ends 0.16 m (Dragon-S, the foam round its rings) and
  0.24 m (Dragon-L, the tips of its propellers) from the centre; "**hit**" means nearer than that. The flight controller tries to keep
  `AVOID_MARGIN` 1.0 m (S) and 2.0 m (L).
- **The drones** are the repository's simulator models. They have not been compared with real ones.
- **The scanner:** points and noise from the data sheets; the brightness of returns is assumed. It sees 6 m
  (planning value for sun), 10 m (dim light) or 20 m, as stated.
- **The ring:** 10 pictures per second. The reach is written beside each result: 2.0 m is ST's typical value for a
  white wall in the dark, **0.8 m and 0.3 m are the planning values for dim light and for day**. Towards the corners
  of a picture the reach falls to 65 %, as with the weakest sensors of ST's table. Noise 1.5 cm + 1 % of the distance,
  10 % of the zones without a reading. A picture reaches the bridge 60 ms after the middle of its exposure; one
  series uses 110 ms, the oldest that `test_latency.c` finds. Noise and delay are assumptions until a real sensor
  has been measured.
- **Delay added by the computer:** the simulator does not wait for the test program, so messages arrive late. "lag"
  is the 99 % value of this extra delay in simulated milliseconds. It makes the distances slightly worse than
  they would be, never better.
- The phone sends velocity orders 20 times per second straight at the obstacle and never brakes. So these
  flights test the flight controller's own stop, the last line of defence. The app has to be slower and earlier.

## The scanner alone: both drones as they are built now

Closest distance in metres, the worst of 2 or 3 runs. No ring is fitted (`ring off`) unless the line says so:

<!-- lidar_stop -->
| Drone | Case | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s | 6 m/s | 8 m/s | lag, ms |
|---|---|---|---|---|---|---|---|---|---|
| S | wall seen from 10 m | 1.07 | 1.08 | 1.07 | 1.12 |  | 1.09 |  | 26 |
| S | wall seen from 6 m |  | 1.09 | 1.10 | 1.07 |  |  |  | 26 |
| S | post 0.1 m thick, 10 m |  | 1.09 |  | 1.22 |  |  |  | 26 |
| S | LD19, wall seen from 6 m |  | 1.09 |  | 1.05 |  |  |  | 26 |
| S | wall seen from 10 m, with a ring as well |  | 1.11 |  | 1.20 |  |  |  | 25 |
| L | wall seen from 10 m |  | 2.11 | 2.12 | 2.15 | 2.16 | 2.07 | **hit** | 26 |
| L | wall seen from 6 m |  | 2.11 | 2.11 | 1.95 | 0.69 |  |  | 26 |
| L | wall seen from 20 m |  |  | 2.10 |  | 2.15 |  | 2.23 | 26 |
| L | trunk 0.3 m thick, 10 m |  |  | 2.14 |  | 2.18 |  |  | 26 |
| L | post 0.1 m thick, 10 m |  |  | 2.14 |  | 2.18 |  |  | 26 |
| L | wall seen from 10 m, with a ring as well |  |  | 2.13 |  | 2.16 |  |  | 26 |
<!-- end -->

**Seen from 10 m (dim light), both drones stop from 6 m/s, seen from 6 m (sun) from 4 m/s.** Faster is too fast for
Dragon-L: with 5 m/s and 6 m it ends 0.45 m before the propeller tips touch the wall, with 8 m/s and 10 m it hits. A trunk and a
thin post are as good as a wall, and a ring beside the scanner changes nothing here. The LD19 sees thin posts later than
the STL-27L (README.md of the firmware, section 7); that was not flown.

False returns all round, as in bright light, while the phone asks Dragon-L for 4 m/s:

<!-- lidar_noise -->
| LiDAR | False returns | Between | Filter | Speed reached | Closest to a wall |
|---|---|---|---|---|---|
| STL-27L | 5% | 0.2 and 12 m | on | 4.03 m/s | 2.15 m |
| STL-27L | 5% | 0.2 and 12 m | off | -0.03 m/s |  |
| STL-27L | 20% | 0.2 and 2 m | on | 4.03 m/s | 2.15 m |
| STL-27L | 20% | 0.2 and 2 m | off | 0.09 m/s |  |
| LD19 | 5% | 0.2 and 12 m | on | 4.03 m/s | 2.14 m |
| LD19 | 5% | 0.2 and 12 m | off | -0.07 m/s |  |
| LD19 | 20% | 0.2 and 2 m | on | 4.03 m/s | 2.13 m |
| LD19 | 20% | 0.2 and 2 m | off | -0.01 m/s |  |
<!-- end -->

### When the scanner falls silent in flight

Dragon-S, scanner alone:

- **Hovering:** the flight controller stayed in GUIDED for all of the 20 s, without a failsafe and without a text.
  The only sign is the proximity bit in SYS_STATUS, which turned unhealthy after 1.1 s. When the scanner spoke again,
  the protection was back after 0.3 s.
- **Held at 1.1 m in front of a wall while the phone goes on ordering 1 m/s:** the drone moved on 2.5 s after the
  scanner's last word and touched the wall after 3.3 s.

So the app has to watch the age of the scanner's data itself and stop when it is older than 0.5 s.

## The ring alone

At its best, a white wall in the dark seen from 2 m:

<!-- stop -->
| Drone | Case | 0.5 m/s | 1 m/s | 1.5 m/s | 2 m/s | 3 m/s | lag, ms |
|---|---|---|---|---|---|---|---|
| S | nose first | 1.11 | 1.12 | 1.03 | 0.67 | **hit** | 25 |
| S | turned 30 deg (between two sensors) | 1.14 | 1.14 | 1.03 | 0.66 | **hit** | 26 |
| S | every reading as old as the oldest | 1.11 | 1.08 | 0.91 | 0.57 | **hit** | 26 |
| L | nose first | 1.88 | 1.53 | 1.16 | 0.68 | **hit** | 26 |
| L | turned 30 deg (between two sensors) | 1.85 | 1.52 | 1.06 | 0.50 | **hit** | 26 |
| L | every reading as old as the oldest | 1.84 | 1.47 | 1.06 | 0.56 | **hit** | 25 |
<!-- end -->

**Up to 2 m/s both drones stop**, also with the wall between two sensors and with the oldest readings possible; at
3 m/s both hit. Dragon-L comes nearer than its margin of 2 m, because it sees the wall no earlier.

With less reach, as in daylight or on dark things:

<!-- stop_reach -->
| Drone | Case | 0.3 m/s | 0.5 m/s | 1 m/s | 1.5 m/s | 2 m/s | lag, ms |
|---|---|---|---|---|---|---|---|
| S | reach 2 m | 1.11 | 1.10 | 1.12 | 1.04 | 0.63 | 25 |
| S | reach 1.5 m | 1.11 | 1.12 | 0.96 | 0.66 | 0.18 | 26 |
| S | reach 0.8 m | 0.73 | 0.65 | 0.33 | **hit** | **hit** | 26 |
| S | reach 0.5 m | 0.46 | 0.33 | **hit** | **hit** | **hit** | 26 |
| S | reach 0.3 m | 0.24 | **hit** | **hit** | **hit** | **hit** | 25 |
| L | reach 2 m | 1.95 | 1.86 | 1.53 | 1.22 | 0.68 | 25 |
| L | reach 1.5 m | 1.50 | 1.38 | 1.03 | 0.61 | **hit** | 26 |
| L | reach 0.8 m | 0.81 | 0.69 | 0.33 | **hit** | **hit** | 25 |
| L | reach 0.5 m | 0.50 | 0.38 | **hit** | **hit** | **hit** | 26 |
| L | reach 0.3 m | 0.30 | **hit** | **hit** | **hit** | **hit** | 25 |
<!-- end -->

**With the planning values nothing is left over.** In dim light (0.8 m) both drones stop from 1 m/s with 17 cm
(Dragon-S) and 9 cm (Dragon-L) between body and wall, and hit at 1.5 m/s. By day (0.3 m) they stop from 0.3 m/s with
8 cm and 6 cm to spare, and hit at 0.5 m/s.

### A post 10 cm thick, also exactly between two sensors

"Boards not turned" is the old attitude of the four corner boards, for comparison:

<!-- post -->
| Drone | Case | 0.3 m/s | 0.5 m/s | 1 m/s | 1.5 m/s | lag, ms |
|---|---|---|---|---|---|---|
| S | reach 2 m, post at 0 deg |  | 1.12 | 1.12 | 1.00 | 25 |
| S | reach 2 m, post at 330 deg |  | 1.08 | 1.08 | 0.88 | 25 |
| S | reach 2 m, post at 330 deg, BOARDS NOT TURNED |  | 1.10 | 1.12 | 0.83 | 26 |
| S | reach 2 m, post at 270 deg |  | 1.14 | 1.07 | 0.84 | 25 |
| S | reach 2 m, post at 270 deg, BOARDS NOT TURNED |  | **hit** | **hit** | **hit** | 26 |
| S | reach 0.8 m, post at 0 deg | 0.74 | 0.64 | 0.35 |  | 25 |
| S | reach 0.8 m, post at 330 deg | 0.68 | 0.61 | 0.36 |  | 26 |
| S | reach 0.8 m, post at 270 deg | 0.65 | 0.53 | 0.29 |  | 26 |
| L | reach 2 m, post at 0 deg |  | 1.86 | 1.50 | 1.06 | 26 |
| L | reach 2 m, post at 330 deg |  | 1.70 | 1.32 | 0.96 | 25 |
| L | reach 2 m, post at 330 deg, BOARDS NOT TURNED |  | 0.33 | **hit** | **hit** | 25 |
| L | reach 2 m, post at 270 deg |  | 1.63 | 1.27 | 0.90 | 26 |
| L | reach 2 m, post at 270 deg, BOARDS NOT TURNED |  | **hit** | **hit** | **hit** | 25 |
| L | reach 0.8 m, post at 0 deg | 0.77 | 0.68 | 0.34 |  | 26 |
| L | reach 0.8 m, post at 330 deg | 0.73 | 0.63 | 0.32 |  | 26 |
| L | reach 0.8 m, post at 270 deg | 0.61 | 0.56 | **hit** |  | 26 |
<!-- end -->

**With the boards turned, the post is seen in every direction**: no hit up to 1.5 m/s with 2 m of reach, and none up
to 0.5 m/s with 0.8 m; at 1 m/s and 0.8 m Dragon-L hits the post at 270 degrees. With the boards as they were, 8 of 12
cases hit; only at 330 degrees on Dragon-S the old blind strip was narrower than the post. A reach of 0.3 m was not
flown: then the ring sees a post between two sensors only when it almost touches (README.md of the firmware, section 6).

### Upward

Dragon-S climbs towards a ceiling. Its highest part is about 0.11 m above the centre; the test counts 0.15 m:

<!-- climb -->
| Upward sensor's reach | Climbing at | Closest to the ceiling | Hangs below it |
|---|---|---|---|
| 2 m | 0.5 m/s | 1.05 m | 1.07 m |
| 2 m | 1 m/s | 1.04 m | 1.06 m |
| 2 m | 2 m/s | **hit** |  |
| 0.8 m | 0.3 m/s | 0.67 m | 1.09 m |
| 0.8 m | 0.5 m/s | 0.5 m | 1.28 m |
| 0.8 m | 1 m/s | **hit** |  |
| 0.3 m | 0.3 m/s | 0.22 m | 0.94 m |
| 0.3 m | 0.5 m/s | **hit** |  |
<!-- end -->

By day (0.3 m) the top sensor stops a climb only up to 0.3 m/s, in dim light up to 0.5 m/s. The scanner sees nothing
above.

Sideways under a ceiling, asked for 1 m/s. Way flown in 5 s, the shortest of three runs; undisturbed it is 4.5 m:

<!-- ceiling -->
| Ceiling above the drone | 0.9 m | 1.2 m | 1.5 m | 1.8 m |
|---|---|---|---|---|
| as built | 0.59 m | 4.58 m | 4.54 m | 4.56 m |
| corner boards not turned | 1.97 m | 4.56 m | 4.53 m | 4.58 m |
| top sensor also counts as looking ahead | 0.7 m | 4.55 m | 4.54 m | 4.6 m |
<!-- end -->

**A ceiling nearer than the margin of 1 m brakes the drone, and more than it did with upright boards:** standing on
a corner, the sensors look up steeply enough to take it for an obstacle ahead. From 1.2 m on it has no effect. The same
goes for the underside of a tree, as far as the ring sees it.

### A scanner that talks but is not configured changes nothing

<!-- lidar_absent -->
| Drone | Case | 0.5 m/s | 1 m/s | lag, ms |
|---|---|---|---|---|
| L | ring only | 1.88 | 1.53 | 26 |
| L | ring; a LiDAR talks but is not configured | 1.86 | 1.56 | 26 |
<!-- end -->

## Low over flat ground

Speed reached. `PRX_IGN_GND` 1 is the repository's setting:

<!-- ground -->
| Drone | Eyes | Asked for | `PRX_IGN_GND` | 2.5 m high | 1.5 m high | 1 m high | 0.7 m high |
|---|---|---|---|---|---|---|---|
| S | ring | 1 m/s | 1 | 1.1 m/s | 1.16 m/s | 1.16 m/s | 1.16 m/s |
| S | ring | 1 m/s | 0 | 1.1 m/s | 1.16 m/s | 1.11 m/s | 0.53 m/s |
| S | scanner | 3 m/s | 1 | 3.14 m/s | 3.19 m/s | 3.15 m/s | 3.17 m/s |
| S | scanner | 3 m/s | 0 | 3.12 m/s | 3.1 m/s | 3.08 m/s | 2.85 m/s |
| L | ring | 1 m/s | 1 | 1.14 m/s | 1.18 m/s | 1.19 m/s | 1.2 m/s |
| L | ring | 1 m/s | 0 | 1.13 m/s | 1.18 m/s | 1.23 m/s | 1.18 m/s |
| L | scanner | 3 m/s | 1 | 3.26 m/s | 3.29 m/s | 3.28 m/s | 3.28 m/s |
| L | scanner | 3 m/s | 0 | 3.11 m/s | 3.12 m/s | 2.91 m/s | 2.73 m/s |
<!-- end -->

As configured, flat ground does not brake the drones at heights down to 0.7 m, neither with the ring nor with the
scanner. With 0 and a ring, 0.7 m above the ground, Dragon-S slows down to half and Dragon-L is pushed up by half a
metre; with 0 and the scanner both lose a little speed.

## Lost phone

`FS_GCS_ENABLE` 4 (fly back along the own path, or land), `FS_GCS_TIMEOUT` 3 s, `MAV_GCS_SYSID` 255: these are the
names in this version (older ones had `SYSID_MYGCS`). Time from the last heartbeat of the phone:

<!-- heartbeat -->
| Case | Failsafe after | Text | Mode then |
|---|---|---|---|
| phone goes silent, bridge keeps talking | 3.06 s | GCS Failsafe | 21 |
| app still sends velocity commands but no heartbeats | 3.06 s | GCS Failsafe | 21 |
| phone silent, monitor laptop (254) sends heartbeats | 3.06 s | GCS Failsafe | 21 |
| the whole bridge dies | 3.08 s | GCS Failsafe | 21 |
| RULE BROKEN ON PURPOSE: a heartbeat with id 255 from the bridge | never |  | 4 |
| phone goes silent, FS_GCS_TIMEOUT 2 | 2.06 s | GCS Failsafe | 21 |
| phone goes silent, FS_GCS_TIMEOUT 5 | 5.08 s | GCS Failsafe | 21 |
<!-- end -->

Mode 21 is SMART_RTL, 4 is GUIDED. The bridge's own heartbeats and obstacle messages went on all the time. The
fifth line breaks the rule on purpose to show that the test would notice.

## A target behind an obstacle ("come back to me")

One position target 20 m ahead in GUIDED, sent once, with something in between. BendyRuler, ArduPilot's own
path planner, needs `OA_TYPE` 1 (then a restart) and, in GUIDED, bit 6 of `GUID_OPTIONS` (64). Both are off in the
repository's settings.

<!-- around -->
| Drone | Case | Speed | Arrived | Closest | Way flown |
|---|---|---|---|---|---|
| S | tree 0.5 m thick; scanner seeing 10 m; as configured, path planner off | 2 m/s | 11.0 s | **hit** | 20.2 m |
| S | tree 0.5 m thick; ring reaching 2 m; margin 5 m | 2 m/s | 13.5 s | **hit** | 22.2 m |
| S | wall 8 m wide; ring reaching 2 m; margin 5 m | 2 m/s | 29.8 s | **hit** | 49.0 m |
| S | tree 0.5 m thick; scanner seeing 10 m; margin 5 m | 2 m/s | 14.5 s | 6.31 m | 25.6 m |
| S | tree 0.5 m thick; scanner seeing 10 m; margin 5 m | 4 m/s | 9.6 s | 5.85 m | 26.2 m |
| S | wall 8 m wide; scanner seeing 10 m; margin 5 m | 4 m/s | 16.9 s | 4.24 m | 43.7 m |
| S | tree 0.5 m thick; scanner seeing 6 m; margin 5 m | 2 m/s | 16.4 s | 3.34 m | 28.4 m |
| S | tree 0.5 m thick; scanner seeing 6 m; margin 1.5 m | 2 m/s | 13.6 s | 1.87 m | 23.4 m |
| S | wall 8 m wide; scanner seeing 6 m; margin 1.5 m | 2 m/s | 19.9 s | 2.3 m | 33.9 m |
| S | tree 0.5 m thick; scanner seeing 10 m; margin 1.5 m | 4 m/s | 8.0 s | 2.22 m | 21.0 m |
| S | wall 8 m wide; scanner seeing 10 m; margin 1.5 m | 4 m/s | 9.5 s | **hit** | 22.1 m |
| S | tree 0.5 m thick; scanner seeing 10 m; margin 5 m, target repeated every second | 2 m/s | 15.4 s | 6.37 m | 30.1 m |
| S | tree 0.5 m thick; scanner seeing 10 m; margin 5 m, target repeated 20 times per second | 2 m/s | no | 4.98 m | 98.3 m |
| L | tree 0.5 m thick; scanner seeing 10 m; as configured, path planner off | 2 m/s | 10.9 s | **hit** | 20.2 m |
| L | tree 0.5 m thick; ring reaching 2 m; margin 5 m | 2 m/s | 14.7 s | 1.36 m | 25.3 m |
| L | wall 8 m wide; ring reaching 2 m; margin 5 m | 2 m/s | 16.9 s | **hit** | 29.5 m |
| L | tree 0.5 m thick; scanner seeing 10 m; margin 5 m | 2 m/s | 14.2 s | 6.33 m | 25.8 m |
| L | tree 0.5 m thick; scanner seeing 10 m; margin 5 m | 4 m/s | 30.3 s | 4.07 m | 89.6 m |
| L | wall 8 m wide; scanner seeing 10 m; margin 5 m | 4 m/s | 21.9 s | 3.62 m | 65.6 m |
| L | tree 0.5 m thick; scanner seeing 6 m; margin 5 m | 2 m/s | 16.9 s | 3.38 m | 28.4 m |
| L | tree 0.5 m thick; scanner seeing 6 m; margin 2 m | 2 m/s | 15.1 s | 2.38 m | 24.6 m |
| L | wall 8 m wide; scanner seeing 6 m; margin 2 m | 2 m/s | 27.2 s | 2.55 m | 45.9 m |
| L | tree 0.5 m thick; scanner seeing 10 m; margin 2 m | 4 m/s | 8.5 s | 2.62 m | 22.3 m |
| L | wall 8 m wide; scanner seeing 10 m; margin 2 m | 4 m/s | 9.5 s | **hit** | 23.1 m |
| L | tree 0.5 m thick; scanner seeing 10 m; margin 5 m, target repeated every second | 2 m/s | 15.1 s | 6.34 m | 28.9 m |
| L | tree 0.5 m thick; scanner seeing 10 m; margin 5 m, target repeated 20 times per second | 2 m/s | no | 3.84 m | 131.5 m |
<!-- end -->

- **As configured the drone flies straight into the tree.** The flight controller's stop function works for velocity
  orders only, not for position targets.
- **BendyRuler with the scanner** took both drones round the tree in every flight, never nearer than 1.86 m, if the
  target was sent once. But with a margin of 1.5 or 2 m both flew right through the wide wall at 4 m/s, although the
  scanner saw it from 10 m: the planner knows a wall only as single points, the nearest one of each 45 degree sector,
  and plans once per second, so it finds gaps that are not there.
- **With the ring alone it is no use**, even at the ring's best: 3 of 4 flights hit.
- **Send the target once.** Every repetition starts the leg anew. Repeated 20 times per second, the drones did not get
  past the tree within a minute; once per second Dragon-L flew 53 m instead of 26.
- The repository's guard script allows the planner only on a straight return, so these flights were made without it.
  What the planner does on returns, and why it is off, is written in `ardupilot/README.md`, "Known limits".

## Other findings

- **Arming.** With nothing in view the flight controller arms, with the scanner alone and with the ring alone. It
  refuses, and says why, 1 s after the scanner or one sensor of the ring has fallen silent, also the one on top (the
  bridge then holds its messages back), without any messages, and with something 0.45 m in front. When the scanner
  speaks again it takes another 8 s, because the bridge has switched its power off in the meantime. After a landing the
  ring may cause a complaint about something 0.35 m away for about 2 s: these are the last readings of the ground.
- **Distances** that ArduPilot reports are the nearest of many noisy points, so they read short: with the ring 3 to 5 cm
  in the median and 10 cm at worst, with the scanner 1 to 4 cm and 6 cm at worst, upward 2 to 8 cm.
- **Directions** were always right, to half a zone of the ring (3.75 degrees): a zone reports its own middle. So a thin
  post that ends 2 degrees beside the border of a 45 degree sector can appear in the next one. In an earlier run this
  happened once in 480 samples.
- **`WP_SPD` does not limit velocity orders.** Dragon-L flew 8.2 m/s when told to fly 8, with `WP_SPD` at 2. Only the
  app limits the speed.

One setting changed at a time, scanner alone, wall seen from 10 m, against the repository's files:

<!-- stop_params -->
| Drone | Case | 2 m/s | 3 m/s | 4 m/s | 5 m/s | lag, ms |
|---|---|---|---|---|---|---|
| S | as configured | 1.08 |  | 1.13 |  | 25 |
| S | PRX_FILT 0.25 | **hit** |  | **hit** |  | 26 |
| S | PRX_FILT 1 | 0.92 |  | 0.94 |  | 25 |
| S | AVOID_ACCEL_MAX 3 | 1.08 |  | 1.13 |  | 26 |
| S | PSC_NE_JERK 5 | 0.57 |  | 0.31 |  | 25 |
| S | PRX_FILT 0.25, AVOID_ACCEL_MAX 3, PSC_NE_JERK 5 | **hit** |  | **hit** |  | 25 |
| L | as configured |  | 2.12 |  | 2.15 | 25 |
| L | PRX_FILT 0.25 |  | 0.85 |  | 0.77 | 26 |
| L | PRX_FILT 1 |  | 1.97 |  | 1.96 | 25 |
| L | AVOID_ACCEL_MAX 3 |  | 2.13 |  | 2.15 | 26 |
| L | PSC_NE_JERK 5 |  | 1.37 |  | 0.96 | 26 |
| L | PRX_FILT 0.25, AVOID_ACCEL_MAX 3, PSC_NE_JERK 5 |  | **hit** |  | **hit** | 26 |
<!-- end -->

Two settings differ from ArduPilot's defaults because they are needed: with the default `PRX_FILT` 0.25 Dragon-S hits
the wall at 2 m/s, and with the default `PSC_NE_JERK` 5 it stops with 16 cm to spare at 4 m/s instead of 98.
`AVOID_ACCEL_MAX` 3 instead of 5 makes no difference here.

## All checks

<!-- checks -->
| Test | Check | Result | Numbers |
|---|---|---|---|
| heartbeat | phone goes silent, bridge keeps talking | pass | "GCS Failsafe" 3.06 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | app still sends velocity commands but no heartbeats | pass | "GCS Failsafe" 3.06 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | phone silent, monitor laptop (254) sends heartbeats | pass | "GCS Failsafe" 3.06 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | the whole bridge dies | pass | "GCS Failsafe" 3.08 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | the bridge was talking all the while | pass | 4 heartbeats and 130 obstacle frames, ids on the wire [(1, 196), (255, 190)] |
| heartbeat | counter-test: with the rule broken the failsafe stays silent | pass | 15 s without phone, mode still 4 |
| heartbeat | phone goes silent, FS_GCS_TIMEOUT 2 | pass | 2.06 s |
| heartbeat | phone goes silent, FS_GCS_TIMEOUT 5 | pass | 5.08 s |
| arming | scanner alone: nothing in range anywhere: proximity healthy, arms | pass | healthy=True, armed=True, no complaints |
| arming | scanner alone: the scanner falls silent on the ground: refuses to arm | pass | unhealthy after 1.0 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True after 8.1 s, armed=True |
| arming | scanner alone: no obstacle messages at all: refuses to arm | pass | unhealthy after 0.7 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True after 0.1 s, armed=True |
| arming | scanner alone: something 0.45 m in front: refuses to arm | pass | ['Proximity 2 deg, 0.42m (want > 0.6m)'] |
| arming | ring alone: nothing in range anywhere: proximity healthy, arms | pass | healthy=True, armed=True, ['Proximity 341 deg, 0.32m (want > 0.6m)'] |
| arming | ring alone: one of seven sensors dies on the ground (bridge holds back): refuses to arm | pass | unhealthy after 1.0 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True after 0.3 s, armed=True |
| arming | ring alone: only the upward sensor dies on the ground: refuses to arm | pass | unhealthy after 1.1 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True after 0.3 s, armed=True |
| arming | ring alone: no obstacle messages at all: refuses to arm | pass | unhealthy after 0.7 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True after 0.1 s, armed=True |
| arming | ring alone: something 0.45 m in front: refuses to arm | pass | ['Proximity 351 deg, 0.41m (want > 0.6m)'] |
| accuracy | nearest distance reported by ArduPilot | pass | worst error -10.2 cm, median -4.7 cm, 480 samples |
| accuracy | in the right direction | pass | 0 samples in a wrong 45 degree sector, 0 less than half a zone (3.75 degrees) across the border to the next |
| accuracy | upward distance: at most 5 cm too long, 25 cm too short | pass | error -8.0 to -2.0 cm, median -5.0 cm, 30 samples |
| accuracy | nothing there, nothing reported | pass | {0: None, 1: None, 2: None, 3: None, 4: None, 5: None, 6: None, 7: None, 'up': None} |
| stop | S nose first, 0.5 m/s | pass | closest 1.11 m from the centre (body 0.16 m), holds at 1.22 m, 3 runs |
| stop | S nose first, 1 m/s | pass | closest 1.12 m from the centre (body 0.16 m), holds at 1.24 m, 3 runs |
| stop | S nose first, 1.5 m/s | pass | closest 1.03 m from the centre (body 0.16 m), holds at 1.31 m, 3 runs |
| stop | S turned 30 deg (between two sensors), 0.5 m/s | pass | closest 1.14 m from the centre (body 0.16 m), holds at 1.16 m, 2 runs |
| stop | S turned 30 deg (between two sensors), 1 m/s | pass | closest 1.14 m from the centre (body 0.16 m), holds at 1.19 m, 2 runs |
| stop | S turned 30 deg (between two sensors), 1.5 m/s | pass | closest 1.03 m from the centre (body 0.16 m), holds at 1.18 m, 2 runs |
| stop | S every reading as old as the oldest, 0.5 m/s | pass | closest 1.11 m from the centre (body 0.16 m), holds at 1.2 m, 2 runs |
| stop | S every reading as old as the oldest, 1 m/s | pass | closest 1.08 m from the centre (body 0.16 m), holds at 1.22 m, 2 runs |
| stop | S every reading as old as the oldest, 1.5 m/s | pass | closest 0.91 m from the centre (body 0.16 m), holds at 1.25 m, 2 runs |
| stop | L nose first, 0.5 m/s | pass | closest 1.88 m from the centre (body 0.24 m), holds at 2.37 m, 3 runs |
| stop | L nose first, 1 m/s | pass | closest 1.53 m from the centre (body 0.24 m), holds at 2.74 m, 3 runs |
| stop | L nose first, 1.5 m/s | pass | closest 1.16 m from the centre (body 0.24 m), holds at 2.14 m, 3 runs |
| stop | L turned 30 deg (between two sensors), 0.5 m/s | pass | closest 1.85 m from the centre (body 0.24 m), holds at 2.35 m, 2 runs |
| stop | L turned 30 deg (between two sensors), 1 m/s | pass | closest 1.52 m from the centre (body 0.24 m), holds at 2.65 m, 2 runs |
| stop | L turned 30 deg (between two sensors), 1.5 m/s | pass | closest 1.06 m from the centre (body 0.24 m), holds at 1.9 m, 2 runs |
| stop | L every reading as old as the oldest, 0.5 m/s | pass | closest 1.84 m from the centre (body 0.24 m), holds at 2.4 m, 2 runs |
| stop | L every reading as old as the oldest, 1 m/s | pass | closest 1.47 m from the centre (body 0.24 m), holds at 2.59 m, 2 runs |
| stop | L every reading as old as the oldest, 1.5 m/s | pass | closest 1.06 m from the centre (body 0.24 m), holds at 1.65 m, 2 runs |
| post | S reach 2 m, post at 0 deg, 0.5 m/s | pass | closest 1.12 m from the centre (body 0.16 m), holds at 1.32 m, 2 runs |
| post | S reach 2 m, post at 0 deg, 1 m/s | pass | closest 1.12 m from the centre (body 0.16 m), holds at 1.49 m, 2 runs |
| post | S reach 2 m, post at 330 deg, 0.5 m/s | pass | closest 1.08 m from the centre (body 0.16 m), holds at 1.19 m, 2 runs |
| post | S reach 2 m, post at 330 deg, 1 m/s | pass | closest 1.08 m from the centre (body 0.16 m), holds at 1.62 m, 2 runs |
| post | S reach 2 m, post at 270 deg, 0.5 m/s | pass | closest 1.14 m from the centre (body 0.16 m), holds at 1.29 m, 2 runs |
| post | S reach 2 m, post at 270 deg, 1 m/s | pass | closest 1.07 m from the centre (body 0.16 m), holds at 1.38 m, 2 runs |
| post | L reach 2 m, post at 0 deg, 0.5 m/s | pass | closest 1.86 m from the centre (body 0.24 m), holds at 2.44 m, 2 runs |
| post | L reach 2 m, post at 0 deg, 1 m/s | pass | closest 1.5 m from the centre (body 0.24 m), holds at 2.4 m, 2 runs |
| post | L reach 2 m, post at 330 deg, 0.5 m/s | pass | closest 1.7 m from the centre (body 0.24 m), holds at 2.76 m, 2 runs |
| post | L reach 2 m, post at 330 deg, 1 m/s | pass | closest 1.32 m from the centre (body 0.24 m), holds at 2.51 m, 2 runs |
| post | L reach 2 m, post at 270 deg, 0.5 m/s | pass | closest 1.63 m from the centre (body 0.24 m), holds at 2.01 m, 2 runs |
| post | L reach 2 m, post at 270 deg, 1 m/s | pass | closest 1.27 m from the centre (body 0.24 m), holds at 2.24 m, 2 runs |
| post | counter-test: with the boards as they were, the post is hit | pass | 8 of 12 cases |
| lidar_accuracy | ArduPilot reports what the LiDAR sees, in the right sector | pass | worst errors: -5.8 cm, -5.5 cm, -5.5 cm, -3.4 cm, -2.4 cm, -3.2 cm |
| lidar_stop | S wall seen from 10 m, 1 m/s | pass | closest 1.07 m from the centre (body 0.16 m), holds at 1.09 m, 3 runs |
| lidar_stop | S wall seen from 10 m, 2 m/s | pass | closest 1.08 m from the centre (body 0.16 m), holds at 1.21 m, 3 runs |
| lidar_stop | S wall seen from 10 m, 3 m/s | pass | closest 1.07 m from the centre (body 0.16 m), holds at 1.32 m, 3 runs |
| lidar_stop | S wall seen from 10 m, 4 m/s | pass | closest 1.12 m from the centre (body 0.16 m), holds at 1.16 m, 3 runs |
| lidar_stop | S wall seen from 6 m, 2 m/s | pass | closest 1.09 m from the centre (body 0.16 m), holds at 1.16 m, 3 runs |
| lidar_stop | S wall seen from 6 m, 3 m/s | pass | closest 1.1 m from the centre (body 0.16 m), holds at 1.29 m, 3 runs |
| lidar_stop | S post 0.1 m thick, 10 m, 2 m/s | pass | closest 1.09 m from the centre (body 0.16 m), holds at 1.48 m, 2 runs |
| lidar_stop | S post 0.1 m thick, 10 m, 4 m/s | pass | closest 1.22 m from the centre (body 0.16 m), holds at 2.62 m, 2 runs |
| lidar_stop | S LD19, wall seen from 6 m, 2 m/s | pass | closest 1.09 m from the centre (body 0.16 m), holds at 1.13 m, 2 runs |
| lidar_stop | S wall seen from 10 m, with a ring as well, 2 m/s | pass | closest 1.11 m from the centre (body 0.16 m), holds at 1.34 m, 2 runs |
| lidar_stop | S wall seen from 10 m, with a ring as well, 4 m/s | pass | closest 1.2 m from the centre (body 0.16 m), holds at 1.54 m, 2 runs |
| lidar_stop | L wall seen from 10 m, 2 m/s | pass | closest 2.11 m from the centre (body 0.24 m), holds at 2.19 m, 3 runs |
| lidar_stop | L wall seen from 10 m, 3 m/s | pass | closest 2.12 m from the centre (body 0.24 m), holds at 2.27 m, 3 runs |
| lidar_stop | L wall seen from 10 m, 4 m/s | pass | closest 2.15 m from the centre (body 0.24 m), holds at 2.35 m, 3 runs |
| lidar_stop | L wall seen from 10 m, 5 m/s | pass | closest 2.16 m from the centre (body 0.24 m), holds at 2.3 m, 3 runs |
| lidar_stop | L wall seen from 6 m, 2 m/s | pass | closest 2.11 m from the centre (body 0.24 m), holds at 2.2 m, 3 runs |
| lidar_stop | L wall seen from 6 m, 3 m/s | pass | closest 2.11 m from the centre (body 0.24 m), holds at 2.3 m, 3 runs |
| lidar_stop | L wall seen from 20 m, 3 m/s | pass | closest 2.1 m from the centre (body 0.24 m), holds at 2.3 m, 2 runs |
| lidar_stop | L wall seen from 20 m, 5 m/s | pass | closest 2.15 m from the centre (body 0.24 m), holds at 2.4 m, 2 runs |
| lidar_stop | L trunk 0.3 m thick, 10 m, 3 m/s | pass | closest 2.14 m from the centre (body 0.24 m), holds at 2.7 m, 2 runs |
| lidar_stop | L trunk 0.3 m thick, 10 m, 5 m/s | pass | closest 2.18 m from the centre (body 0.24 m), holds at 3.47 m, 2 runs |
| lidar_stop | L post 0.1 m thick, 10 m, 3 m/s | pass | closest 2.14 m from the centre (body 0.24 m), holds at 2.69 m, 2 runs |
| lidar_stop | L post 0.1 m thick, 10 m, 5 m/s | pass | closest 2.18 m from the centre (body 0.24 m), holds at 3.52 m, 2 runs |
| lidar_stop | L wall seen from 10 m, with a ring as well, 3 m/s | pass | closest 2.13 m from the centre (body 0.24 m), holds at 2.31 m, 2 runs |
| lidar_stop | L wall seen from 10 m, with a ring as well, 5 m/s | pass | closest 2.16 m from the centre (body 0.24 m), holds at 2.29 m, 2 runs |
| lidar_absent | LiDAR not configured: same closest distances | pass | [1.88, 1.53] m and [1.86, 1.56] m |
| lidar_noise | with false returns the drone still flies 4 m/s | pass | STL-27L 5%: 4.03 m/s, STL-27L 20%: 4.03 m/s, LD19 5%: 4.03 m/s, LD19 20%: 4.03 m/s |
| lidar_noise | and still stops in front of a wall | pass | 2.15 m, 2.15 m, 2.14 m, 2.13 m |
| lidar_noise | counter-test: without the filter it can hardly move | pass | STL-27L 5%: -0.03 m/s, STL-27L 20%: 0.09 m/s, LD19 5%: -0.07 m/s, LD19 20%: -0.01 m/s |
| frames_stop | scanner falls silent while hovering: ArduCopter does nothing by itself | pass | mode still 4 after 20 s, messages [] |
| frames_stop | but reports it: proximity bit in SYS_STATUS turns unhealthy | pass | 1.1 s after the scanner's last word |
| frames_stop | the scanner works again: so does the protection | pass | healthy again after 0.3 s |
| frames_stop | scanner falls silent in front of a wall, phone keeps pushing: protection is gone | pass | held at 1.09 m, moves on 2.5 s after the scanner's last word, reaches the wall after 3.3 s (expected behaviour of ArduCopter, the app must react) |
| ceiling_test | climbing at up to 1 m/s towards a white ceiling in the dark: stops below it | pass | 0.5 m/s: closest 1.05 m, 1 m/s: closest 1.04 m (AVOID_MARGIN 1) |
| ceiling_test | a ceiling farther away than the margin does not brake the drone | pass | way flown in 5 s at 1 m/s: 0.59 m with 0.9 m above, 4.58 m with 1.2 m above, 4.54 m with 1.5 m above, 4.56 m with 1.8 m above |
| ground | ring low over flat ground: the ground does not brake the drone | pass | asked for 1 m/s: S 2.5 m: 1.1 m/s; S 1.5 m: 1.16 m/s; S 1.0 m: 1.16 m/s; S 0.7 m: 1.16 m/s; L 2.5 m: 1.14 m/s; L 1.5 m: 1.18 m/s; L 1.0 m: 1.19 m/s; L 0.7 m: 1.2 m/s |
| ground | scanner low over flat ground: the ground does not brake the drone | pass | asked for 3 m/s: S 2.5 m: 3.14 m/s; S 1.5 m: 3.19 m/s; S 1.0 m: 3.15 m/s; S 0.7 m: 3.17 m/s; L 2.5 m: 3.26 m/s; L 1.5 m: 3.29 m/s; L 1.0 m: 3.28 m/s; L 0.7 m: 3.28 m/s |
| around | BendyRuler flies round a tree at 2 m/s when the scanner sees it and the target is sent once | pass | S closest 6.31 m, 14.5 s; S closest 3.34 m, 16.4 s; L closest 6.33 m, 14.2 s; L closest 3.38 m, 16.9 s |
<!-- end -->
