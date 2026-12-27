# Flights in the simulator

The bridge's real code (`core/`, as a library) between the real ArduCopter 4.7.3 in its simulator (SITL, commit
d9c5097) and a simulated phone. Every byte passes through the bridge as on the drone: telemetry, commands, the
heartbeats of system 255, the 8 x 8 pictures of seven simulated sensors, and the packets of a simulated LiDAR.

Flown on 27 December 2026 with the flight-controller settings of commit 6826405 (`ardupilot/params`, lithium-ion
battery), the sensor positions from the CAD, and a set of obstacle messages every 30 to 70 ms. The obstacle settings
have not changed since; the arming and lost-phone tests also pass with the newer files (stop switch, guard script 3).

**All 64 checks passed.** In short:

- The ring alone lets the flight controller stop both drones in front of a wall from up to 3 m/s; 4 m/s is too
  fast. With a LiDAR, Dragon-L stops from 6 m/s.
- The flight controller notices a lost phone after 3.1 to 3.4 s although the bridge goes on talking.
- It refuses to arm without working obstacle sensors. **In flight it does not react when their messages stop**; the
  app has to.
- A position target behind a tree is flown straight into the tree unless ArduPilot's path planner is on.

## Run it again

```
sim/setup_ardupilot.sh                                      # once: builds the simulator
cmake -S firmware/link -B ~/build-link/host && cmake --build ~/build-link/host -j
cd firmware/link/tests/sitl
export DRAGON_LINK_LIB=~/build-link/host/libdragon_link.so
python run_tests.py                 # everything, about an hour; writes results.json and the tables below
python run_tests.py stop            # one test; --list shows their names, --report only rewrites the tables
```

Needs pymavlink, numpy and pyyaml. One simulator runs at a time (instance 60), at three times real speed. `results.json`
has the details of every run and all settings used.

## How far to trust the numbers

- **Distances** are from the drone's centre to the obstacle. The body ends 0.153 m (Dragon-S) and 0.276 m
  (Dragon-L) from the centre; "**hit**" means nearer than that. The flight controller tries to keep
  `AVOID_MARGIN` 1.0 m (S) and 2.0 m (L).
- **The drones** are the repository's simulator models. They have not been compared with real ones.
- **The sensors:** 10 pictures per second, 3.5 m range, noise 1.5 cm + 1 % of the distance, 5 % of the zones
  without a reading. A picture reaches the bridge 60 ms after the middle of its exposure; one series uses
  110 ms, the oldest that `test_latency.c` finds. All of this except the range is an assumption until a real sensor
  has been measured.
- **The LiDARs:** points and noise from the data sheets; the brightness of returns is assumed.
- **Delay added by the computer:** the simulator does not wait for the test program, so messages arrive late. "lag"
  is the 99 % value of this extra delay in simulated milliseconds. It makes the distances slightly worse than
  they would be, never better.
- The phone sends velocity orders 20 times per second straight at the obstacle and never brakes. So these
  flights test the flight controller's own stop, the last line of defence. The app has to be slower and earlier.

## Stopping in front of a wall, ring only

Closest distance in metres, the worst of 2 or 3 runs:

<!-- stop -->
| Drone | Case | 1 m/s | 2 m/s | 3 m/s | 4 m/s | lag, ms |
|---|---|---|---|---|---|---|
| S | nose first | 1.10 | 1.09 | 0.99 | **hit** | 25 |
| S | turned 30 deg (between two sensors) | 1.13 | 1.11 | 1.06 | 0.59 | 25 |
| S | every reading as old as the oldest | 1.07 | 1.02 | 0.92 | **hit** | 25 |
| L | nose first | 2.21 | 2.17 | 1.36 | 0.28 | 26 |
| L | turned 30 deg (between two sensors) | 2.18 | 2.20 | 1.97 | 0.78 | 26 |
| L | every reading as old as the oldest | 2.16 | 2.04 | 1.25 | **hit** | 26 |
<!-- end -->

**Up to 3 m/s both drones stop in time**, also with the obstacle between two sensors and with the oldest readings
possible. 4 m/s is too fast: in the worst case both hit the wall. While the phone goes on pushing, the drone waits
1.2 to 1.4 m (S) and 2.4 to 2.8 m (L) in front of the wall.

With less range, as in sunlight (about 2.5 m expected) or on dark surfaces:

<!-- stop_reach -->
| Drone | Case | 1 m/s | 1.5 m/s | 2 m/s | 2.5 m/s | 3 m/s | 4 m/s | lag, ms |
|---|---|---|---|---|---|---|---|---|
| S | range 3.5 m | 1.12 | 1.09 | 1.10 | 1.06 | 0.98 | **hit** | 27 |
| S | range 3 m | 1.11 | 1.09 | 1.08 | 1.07 | 0.73 | **hit** | 27 |
| S | range 2.5 m | 1.11 | 1.08 | 1.04 | 0.74 | 0.30 | **hit** | 26 |
| S | range 2 m | 1.12 | 1.03 | 0.74 | 0.28 | **hit** | **hit** | 25 |
| S | range 1.5 m | 0.98 | 0.74 | 0.25 | **hit** | **hit** | **hit** | 27 |
| L | range 3.5 m | 2.19 | 2.21 | 2.14 | 1.83 | 1.40 | 0.31 | 26 |
| L | range 3 m | 2.19 | 2.06 | 1.80 | 1.39 | 0.87 | **hit** | 27 |
| L | range 2.5 m | 2.03 | 1.73 | 1.34 | 0.83 | 0.37 | **hit** | 26 |
| L | range 2 m | 1.54 | 1.30 | 0.89 | 0.40 | **hit** | **hit** | 28 |
| L | range 1.5 m | 1.09 | 0.66 | **hit** | **hit** | **hit** | **hit** | 26 |
<!-- end -->

In the sun, with 2.5 m, 3 m/s ends 15 cm (S) and 9 cm (L) before the body touches the wall, which is luck and not a
margin. 2 m/s still leaves about a metre.

## With a LiDAR

<!-- lidar_stop -->
| Drone | Case | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s | 6 m/s | 8 m/s | lag, ms |
|---|---|---|---|---|---|---|---|---|---|
| L | LiDAR, wall seen from 10 m |  | 2.22 | 2.20 | 2.22 | 2.23 | 2.18 | **hit** | 27 |
| L | LiDAR, wall seen from 20 m |  |  | 2.20 |  | 2.27 |  | 2.33 | 26 |
| L | LiDAR, trunk 0.3 m thick seen from 10 m |  |  | 2.25 |  | 2.27 |  |  | 25 |
| S | LiDAR, wall seen from 10 m | 1.08 | 1.09 | 1.07 | 1.18 |  |  |  | 26 |
| S | LD19, wall seen from 6 m |  | 1.10 |  | 1.05 |  |  |  | 26 |
<!-- end -->

**Seen from 10 m, Dragon-L stops from 6 m/s**, and Dragon-S from 4 m/s, the fastest that was tried. For 8 m/s the
wall has to be seen from farther away. A thin trunk is as good as a wall.

A LiDAR that talks but is not configured changes nothing:

<!-- lidar_absent -->
| Drone | Case | 1 m/s | 2 m/s | lag, ms |
|---|---|---|---|---|
| L | ring only | 2.21 | 2.14 | 26 |
| L | ring; a LiDAR talks but is not configured | 2.21 | 2.17 | 28 |
<!-- end -->

False returns all round, as in bright light, while the phone asks Dragon-L for 4 m/s:

<!-- lidar_noise -->
| LiDAR | False returns | Between | Filter | Speed reached | Closest to a wall |
|---|---|---|---|---|---|
| STL-27L | 5% | 0.2 and 12 m | on | 4.03 m/s | 2.25 m |
| STL-27L | 5% | 0.2 and 12 m | off | -0.02 m/s |  |
| STL-27L | 20% | 0.2 and 2 m | on | 4.03 m/s | 2.23 m |
| STL-27L | 20% | 0.2 and 2 m | off | -0.01 m/s |  |
| LD19 | 5% | 0.2 and 12 m | on | 4.03 m/s | 2.25 m |
| LD19 | 5% | 0.2 and 12 m | off | 0.18 m/s |  |
| LD19 | 20% | 0.2 and 2 m | on | 4.03 m/s | 2.25 m |
| LD19 | 20% | 0.2 and 2 m | off | 0.04 m/s |  |
<!-- end -->

## Lost phone

`FS_GCS_ENABLE` 4 (fly back along the own path, or land), `FS_GCS_TIMEOUT` 3 s, `MAV_GCS_SYSID` 255: these are the
names in this version (older ones had `SYSID_MYGCS`). Time from the last heartbeat of the phone:

<!-- heartbeat -->
| Case | Failsafe after | Text | Mode then |
|---|---|---|---|
| phone goes silent, bridge keeps talking | 3.06 s | GCS Failsafe | 21 |
| app still sends velocity commands but no heartbeats | 3.36 s | GCS Failsafe | 21 |
| phone silent, monitor laptop (254) sends heartbeats | 3.08 s | GCS Failsafe | 21 |
| the whole bridge dies | 3.08 s | GCS Failsafe | 21 |
| RULE BROKEN ON PURPOSE: a heartbeat with id 255 from the bridge | never |  | 4 |
| phone goes silent, FS_GCS_TIMEOUT 2 | 2.06 s | GCS Failsafe | 21 |
| phone goes silent, FS_GCS_TIMEOUT 5 | 5.02 s | GCS Failsafe | 21 |
<!-- end -->

Mode 21 is SMART_RTL, 4 is GUIDED. The bridge's own heartbeats and obstacle messages went on all the time. The
fifth line breaks the rule on purpose to show that the test would notice.

## When the obstacle messages stop in flight

- **Hovering:** the flight controller stayed in GUIDED for all of the 20 s, without a failsafe and without a text.
  The only sign is the proximity bit in SYS_STATUS, which turned unhealthy after 0.6 s.
- **Held at 1.21 m in front of a wall while the phone goes on ordering 1 m/s:** the drone moved on 2.0 s after the last
  message and touched the wall after 2.9 s.

So the app has to watch the age of the ring's data itself and stop when it is older than 0.5 s.

## A target behind an obstacle ("come back to me")

One position target 20 m ahead in GUIDED, sent once, with something in between. BendyRuler, ArduPilot's own
path planner, needs `OA_TYPE` 1 (then a restart) and bit 6 of `GUID_OPTIONS` (64); it is off in the
repository's settings.

<!-- around -->
| Drone | Case | Speed | Arrived | Closest | Way flown |
|---|---|---|---|---|---|
| S | tree 0.5 m thick; ring; as configured (OA_TYPE 0) | 2 m/s | 10.9 s | **hit** | 20.2 m |
| S | tree 0.5 m thick; ring; BendyRuler | 2 m/s | 21.1 s | 2.17 m | 32.8 m |
| S | tree 0.5 m thick; ring; BendyRuler | 4 m/s | 14.1 s | 1.96 m | 33.7 m |
| S | tree 0.5 m thick; ring; BendyRuler, OA_MARGIN_MAX 1.0 | 2 m/s | 14.9 s | 0.38 m | 23.0 m |
| S | wall 8 m wide; ring; BendyRuler | 2 m/s | 53.1 s | 2.1 m | 81.8 m |
| S | wall 8 m wide; ring; BendyRuler, OA_MARGIN_MAX 1.0 | 2 m/s | 25.2 s | 0.52 m | 39.3 m |
| S | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler | 2 m/s | 15.5 s | 5.88 m | 27.2 m |
| S | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler | 4 m/s | 14.1 s | 4.56 m | 33.8 m |
| S | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, OA_MARGIN_MAX 1.0 | 4 m/s | 11.2 s | 1.61 m | 21.2 m |
| S | wall 8 m wide; LiDAR seeing 10 m; BendyRuler | 4 m/s | 23.2 s | 5.71 m | 66.1 m |
| S | wall 8 m wide; LiDAR seeing 10 m; BendyRuler, OA_MARGIN_MAX 1.0 | 4 m/s | 9.7 s | **hit** | 21.2 m |
| S | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, target repeated every second | 2 m/s | 19.3 s | 6.03 m | 31.2 m |
| S | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, target repeated 20 times per second | 2 m/s | no | 7.0 m | 52.0 m |
| L | tree 0.5 m thick; ring; as configured (OA_TYPE 0) | 2 m/s | 10.9 s | **hit** | 20.2 m |
| L | tree 0.5 m thick; ring; BendyRuler | 2 m/s | 17.0 s | 1.97 m | 26.7 m |
| L | tree 0.5 m thick; ring; BendyRuler | 4 m/s | 14.8 s | 3.05 m | 32.7 m |
| L | tree 0.5 m thick; ring; BendyRuler, OA_MARGIN_MAX 1.6 | 2 m/s | 15.9 s | 1.54 m | 23.7 m |
| L | wall 8 m wide; ring; BendyRuler | 2 m/s | 22.2 s | 2.11 m | 36.4 m |
| L | wall 8 m wide; ring; BendyRuler, OA_MARGIN_MAX 1.6 | 2 m/s | 32.5 s | 0.62 m | 49.1 m |
| L | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler | 2 m/s | 17.2 s | 6.04 m | 28.7 m |
| L | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler | 4 m/s | 12.0 s | 7.72 m | 29.6 m |
| L | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, OA_MARGIN_MAX 1.6 | 4 m/s | 9.6 s | 2.79 m | 21.4 m |
| L | wall 8 m wide; LiDAR seeing 10 m; BendyRuler | 4 m/s | 16.5 s | 5.1 m | 46.5 m |
| L | wall 8 m wide; LiDAR seeing 10 m; BendyRuler, OA_MARGIN_MAX 1.6 | 4 m/s | 12.5 s | 1.52 m | 29.5 m |
| L | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, target repeated every second | 2 m/s | 19.6 s | 6.79 m | 27.2 m |
| L | tree 0.5 m thick; LiDAR seeing 10 m; BendyRuler, target repeated 20 times per second | 2 m/s | no | 5.06 m | 128.6 m |
<!-- end -->

- **As configured the drone flies straight into the tree.** The flight controller's stop function works for velocity
  orders only, not for position targets.
- **With BendyRuler, its default margin (`OA_MARGIN_MAX` 5 m) and the target sent once it always arrived and never
  came nearer than 1.96 m**, with the ring alone and with a LiDAR. The detours are long: up to 82 m of flight for 20 m.
- **Do not reduce the margin.** With 1 m, Dragon-S flew right through the wide wall at 4 m/s although the LiDAR saw it
  from 10 m, and passed a tree at 0.38 m. ArduPilot's planner knows a wall only as single points, the nearest one of
  each 45 degree sector, and plans once per second, so it finds gaps that are not there. In an earlier series, not
  stored here, this happened to both drones.
- **Send the target once.** Every repetition starts the leg anew and forgets the way round. Repeated 20 times per
  second, the drone did not get past the tree within a minute; once per second did no harm here.

## Other findings

- **Arming.** With nothing in view the flight controller arms. It refuses, and says why, with one dead sensor in the
  ring, with a dead sensor on top (the bridge then holds its messages back), without any messages, and with
  something 0.45 m in front. After a landing it may complain about something 0.3 m away for about 2 s: these are
  the last readings of the ground.
- **Distances** that ArduPilot reports are the nearest of many noisy zones, so they read short: 3 to 7 cm in the
  median, 23 cm at worst, and never in a wrong sector. Upward it is the same, 3 to 12 cm short; that is why the check
  allows 25 cm too short but only 5 cm too long. Things only the LiDAR sees: at most 9 cm short.
- **A post 10 cm thick**, 2 m away, was missed in 23 of 96 samples: at 2 of the 8 headings it stood in the blind strip
  between two sensors (README.md of the firmware, section 6).
- **Ceiling.** Climbing at 2 m/s the drone comes to 0.88 m below it and settles at 1.06 m. It can fly sideways with a
  ceiling 1.2 m above. If the top sensor also fed the faces, that ceiling would brake it: 3.8 instead of 4.5 m in 5 s.
- **Ground.** As configured (`PRX_IGN_GND` 1), flat ground does not brake the drones at heights down to 0.7 m. With 0,
  Dragon-L slowed down to 0.45 m/s at 1 m height, Dragon-S to 0.8 m/s at 0.7 m.
- **`WP_SPD` does not limit velocity orders.** Dragon-L flew 8.2 m/s when told to fly 8, with `WP_SPD` at 5. Only the
  app limits the speed.

One setting changed at a time, ring only, against the repository's files:

<!-- stop_params -->
| Drone | Case | 2 m/s | 3 m/s | lag, ms |
|---|---|---|---|---|
| S | as configured | 1.09 | 1.03 | 28 |
| S | PRX_FILT 0.25 | 0.28 | 0.17 | 26 |
| S | PRX_FILT 1 | 0.93 | 0.83 | 29 |
| S | AVOID_ACCEL_MAX 3 | 1.09 | 0.77 | 28 |
| S | PSC_NE_JERK 5 | 0.54 | **hit** | 27 |
| S | PRX_FILT 0.25, AVOID_ACCEL_MAX 3, PSC_NE_JERK 5 | **hit** | **hit** | 28 |
| L | as configured | 2.13 | 1.41 | 26 |
| L | PRX_FILT 0.25 | 1.57 | 1.18 | 27 |
| L | PRX_FILT 1 | 2.00 | 1.33 | 28 |
| L | AVOID_ACCEL_MAX 3 | 2.04 | 0.97 | 28 |
| L | PSC_NE_JERK 5 | 1.49 | 0.44 | 26 |
| L | PRX_FILT 0.25, AVOID_ACCEL_MAX 3, PSC_NE_JERK 5 | 0.90 | **hit** | 26 |
<!-- end -->

Three settings differ from ArduPilot's defaults, and they are needed: with the default `PRX_FILT` 0.25 Dragon-S stops
only 13 cm before its body touches the wall at 2 m/s, with the default `PSC_NE_JERK` 5 it hits at 3 m/s, and with all
three defaults it hits at 2 m/s. `AVOID_ACCEL_MAX` 3 instead of 5 costs 0.3 to 0.4 m at 3 m/s.

## All checks

<!-- checks -->
| Test | Check | Result | Numbers |
|---|---|---|---|
| heartbeat | phone goes silent, bridge keeps talking | pass | "GCS Failsafe" 3.06 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | app still sends velocity commands but no heartbeats | pass | "GCS Failsafe" 3.36 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | phone silent, monitor laptop (254) sends heartbeats | pass | "GCS Failsafe" 3.08 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | the whole bridge dies | pass | "GCS Failsafe" 3.08 s after the last phone heartbeat (FS_GCS_TIMEOUT 3), mode 21 |
| heartbeat | the bridge was talking all the while | pass | 4 heartbeats and 137 obstacle frames, ids on the wire [(1, 196), (255, 190)] |
| heartbeat | counter-test: with the rule broken the failsafe stays silent | pass | 15 s without phone, mode still 4 |
| heartbeat | phone goes silent, FS_GCS_TIMEOUT 2 | pass | 2.06 s |
| heartbeat | phone goes silent, FS_GCS_TIMEOUT 5 | pass | 5.02 s |
| arming | nothing in range anywhere: proximity healthy, arms | pass | healthy=True, armed=True, ['Proximity 238 deg, 0.29m (want > 0.6m)'] |
| arming | one of seven sensors dies on the ground (bridge holds back): refuses to arm | pass | unhealthy after 1.2 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True, armed=True |
| arming | only the upward sensor dies on the ground: refuses to arm | pass | unhealthy after 1.1 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True, armed=True |
| arming | no obstacle frames at all: refuses to arm | pass | unhealthy after 0.7 s, arm command result 4, reason ['PRX1: No Data'] |
| arming | back again: arms | pass | healthy=True, armed=True |
| arming | something 0.45 m in front: refuses to arm | pass | ['Proximity 350 deg, 0.42m (want > 0.6m)'] |
| accuracy | nearest distance reported by ArduPilot | pass | worst error -22.9 cm, median -7.2 cm, 384 samples |
| accuracy | in the right direction | pass | 0 samples in a wrong 45 degree sector |
| accuracy | upward distance: at most 5 cm too long, 25 cm too short | pass | error -12.0 to -3.0 cm, median -8.0 cm, 30 samples |
| accuracy | nothing there, nothing reported | pass | {0: None, 1: None, 2: None, 3: None, 4: None, 5: None, 6: None, 7: None, 'up': None} |
| stop | S nose first, 1 m/s | pass | closest 1.1 m from the centre (body 0.15 m), holds at 1.22 m, 3 runs |
| stop | S nose first, 2 m/s | pass | closest 1.09 m from the centre (body 0.15 m), holds at 1.33 m, 3 runs |
| stop | S nose first, 3 m/s | pass | closest 0.99 m from the centre (body 0.15 m), holds at 1.41 m, 3 runs |
| stop | S turned 30 deg (between two sensors), 1 m/s | pass | closest 1.13 m from the centre (body 0.15 m), holds at 1.25 m, 2 runs |
| stop | S turned 30 deg (between two sensors), 2 m/s | pass | closest 1.11 m from the centre (body 0.15 m), holds at 1.2 m, 2 runs |
| stop | S turned 30 deg (between two sensors), 3 m/s | pass | closest 1.06 m from the centre (body 0.15 m), holds at 1.19 m, 2 runs |
| stop | S every reading as old as the oldest, 1 m/s | pass | closest 1.07 m from the centre (body 0.15 m), holds at 1.23 m, 2 runs |
| stop | S every reading as old as the oldest, 2 m/s | pass | closest 1.02 m from the centre (body 0.15 m), holds at 1.37 m, 2 runs |
| stop | S every reading as old as the oldest, 3 m/s | pass | closest 0.92 m from the centre (body 0.15 m), holds at 1.35 m, 2 runs |
| stop | L nose first, 1 m/s | pass | closest 2.21 m from the centre (body 0.28 m), holds at 2.36 m, 3 runs |
| stop | L nose first, 2 m/s | pass | closest 2.17 m from the centre (body 0.28 m), holds at 2.39 m, 3 runs |
| stop | L nose first, 3 m/s | pass | closest 1.36 m from the centre (body 0.28 m), holds at 2.61 m, 3 runs |
| stop | L turned 30 deg (between two sensors), 1 m/s | pass | closest 2.18 m from the centre (body 0.28 m), holds at 2.37 m, 2 runs |
| stop | L turned 30 deg (between two sensors), 2 m/s | pass | closest 2.2 m from the centre (body 0.28 m), holds at 2.4 m, 2 runs |
| stop | L turned 30 deg (between two sensors), 3 m/s | pass | closest 1.97 m from the centre (body 0.28 m), holds at 2.36 m, 2 runs |
| stop | L every reading as old as the oldest, 1 m/s | pass | closest 2.16 m from the centre (body 0.28 m), holds at 2.36 m, 2 runs |
| stop | L every reading as old as the oldest, 2 m/s | pass | closest 2.04 m from the centre (body 0.28 m), holds at 2.42 m, 2 runs |
| stop | L every reading as old as the oldest, 3 m/s | pass | closest 1.25 m from the centre (body 0.28 m), holds at 2.77 m, 2 runs |
| lidar_accuracy | ArduPilot reports what the LiDAR sees, in the right sector | pass | worst errors: -4.9 cm, -3.6 cm, -8.8 cm, -3.5 cm, -1.5 cm, -5.5 cm |
| lidar_stop | L LiDAR, wall seen from 10 m, 2 m/s | pass | closest 2.22 m, holds at 2.39 m, 3 runs |
| lidar_stop | L LiDAR, wall seen from 10 m, 3 m/s | pass | closest 2.2 m, holds at 2.54 m, 3 runs |
| lidar_stop | L LiDAR, wall seen from 10 m, 4 m/s | pass | closest 2.22 m, holds at 2.75 m, 3 runs |
| lidar_stop | L LiDAR, wall seen from 10 m, 5 m/s | pass | closest 2.23 m, holds at 2.83 m, 3 runs |
| lidar_stop | L LiDAR, wall seen from 20 m, 3 m/s | pass | closest 2.2 m, holds at 2.55 m, 2 runs |
| lidar_stop | L LiDAR, wall seen from 20 m, 5 m/s | pass | closest 2.27 m, holds at 2.77 m, 2 runs |
| lidar_stop | L LiDAR, trunk 0.3 m thick seen from 10 m, 3 m/s | pass | closest 2.25 m, holds at 3.18 m, 2 runs |
| lidar_stop | L LiDAR, trunk 0.3 m thick seen from 10 m, 5 m/s | pass | closest 2.27 m, holds at 3.74 m, 2 runs |
| lidar_stop | S LiDAR, wall seen from 10 m, 1 m/s | pass | closest 1.08 m, holds at 1.21 m, 3 runs |
| lidar_stop | S LiDAR, wall seen from 10 m, 2 m/s | pass | closest 1.09 m, holds at 1.35 m, 3 runs |
| lidar_stop | S LiDAR, wall seen from 10 m, 3 m/s | pass | closest 1.07 m, holds at 1.51 m, 3 runs |
| lidar_stop | S LiDAR, wall seen from 10 m, 4 m/s | pass | closest 1.18 m, holds at 1.35 m, 3 runs |
| lidar_stop | S LD19, wall seen from 6 m, 2 m/s | pass | closest 1.1 m, holds at 1.32 m, 2 runs |
| lidar_stop | S LD19, wall seen from 6 m, 4 m/s | pass | closest 1.05 m, holds at 1.61 m, 2 runs |
| lidar_absent | LiDAR not configured: same closest distances | pass | [2.21, 2.14] m and [2.21, 2.17] m |
| lidar_noise | with false returns the drone still flies 4 m/s | pass | STL-27L 5%: 4.03 m/s, STL-27L 20%: 4.03 m/s, LD19 5%: 4.03 m/s, LD19 20%: 4.03 m/s |
| lidar_noise | and still stops in front of a wall | pass | 2.25 m, 2.23 m, 2.25 m, 2.25 m |
| lidar_noise | counter-test: without the filter it can hardly move | pass | STL-27L 5%: -0.02 m/s, STL-27L 20%: -0.01 m/s, LD19 5%: 0.18 m/s, LD19 20%: 0.04 m/s |
| frames_stop | frames stop while hovering: ArduCopter does nothing by itself | pass | mode still 4 after 20 s, messages [] |
| frames_stop | but reports it: proximity bit in SYS_STATUS turns unhealthy | pass | 0.6 s after the last frame |
| frames_stop | frames stop in front of a wall, phone keeps pushing: protection is gone | pass | held at 1.21 m, moves on 2.0 s after the last frame, reaches the wall after 2.94 s (expected behaviour of ArduCopter, the app must react) |
| ceiling_test | climbing at 2 m/s towards a ceiling: stops below it | pass | closest 0.88 m, holds at 1.06 m (AVOID_MARGIN 1) |
| ceiling_test | flies sideways at 1 m/s under a ceiling | pass | speed reached: 1.11 m/s with 1.2 m above, 1.07 m/s with 1.5 m above, 1.06 m/s with 2.0 m above, 1.07 m/s with 2.5 m above, 1.05 m/s with 3.0 m above |
| ground | low over flat ground at 1 m/s: the ground does not brake the drone | pass | S 2.5 m: 1.08 m/s; S 1.5 m: 1.09 m/s; S 1.0 m: 1.1 m/s; S 0.7 m: 1.09 m/s; L 2.5 m: 1.13 m/s; L 1.5 m: 1.22 m/s; L 1.0 m: 1.21 m/s; L 0.7 m: 1.2 m/s |
| around | BendyRuler flies round a tree at 2 m/s when the target is sent once | pass | S closest 2.17 m, 21.1 s; S closest 0.38 m, 14.9 s; S closest 5.88 m, 15.5 s; L closest 1.97 m, 17.0 s; L closest 1.54 m, 15.9 s; L closest 6.04 m, 17.2 s |
<!-- end -->
