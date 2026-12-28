# Dragon — system design

Two home-built quadcopters that carry an uncased iPhone Pro. The phone is the
only camera and does the tracking, shot planning and obstacle mapping; a small
flight controller keeps the aircraft stable and brings it down when the phone fails. Nobody flies it by hand:
the owner commands by voice, AirPods buttons and body gestures, and carries a
pocket stop switch that can only land the drone or stop its motors.

Evidence level is marked throughout: **[sim]** flown in a simulator here,
**[model]** calculated, **[est]** estimate, **[src]** from a cited source.
**Nothing has been built or flown yet.** Section 11 says what each claim rests on.

## 1. Requirements and how the design answers them

| Requirement (owner's words, condensed) | Design answer |
|---|---|
| iPhone is the camera and the brain; no case, no extra phone weight | Phone rides in a clamp-by-the-ends cradle; all vision and planning run on it; the flight controller only flies |
| Small drone for tight spaces and near people, small battery | **Dragon-S**: 90 mm props inside ring guards with a guard of thin bars above each, 255 x 274 mm, low speed, 4S pack |
| Big drone for high wind and height | **Dragon-L**: open 7-inch props, 6S. Rated for 13 m/s wind with gusts to 17 on its LiPo pack, 10 and 14 on its Li-ion pack [sim] |
| Follows and films me from many angles | Subject tracker + shot planner (`core/`), tilt cradle, electronic horizon levelling |
| No remote; AI tracking only; gestures and voice via AirPods | Sections 7 and 8. With the owner's agreement a pocket stop switch was added: it cannot steer, it lands the drone or stops its motors when the phone has failed |
| I can plan a flight path and it flies it | Flight-plan editor in the app: a timeline of shots and map waypoints (section 7) |
| Finds a way round obstacles and comes back to me | Scanning LiDAR + phone depth + retrace-my-path return; a ring of close-range sensors as an option (section 6) |
| Small, light, low-power electronics; open source where possible | One H743 flight controller and one small custom link board per drone; ArduPilot |
| US rules | Section 9 and `research/us-regulations.md` |
| Order parts online, assemble and solder at home; budget $900–1,500 | Section 10 and `BOM.md` |

## 2. The two aircraft

Dragon-S has one battery, a LiPo pack. Dragon-L has two; its values are for the Li-ion pack / the LiPo pack.

| | Dragon-S | Dragon-L |
|---|---|---|
| Role | close, low, slow: trails, courtyards, indoor-size spaces | wind, height, wide scenery |
| Props / motors | 4 x 90 mm 3-blade in ring guards, with a guard of thin bars above each / EMAX ECO II 2004 3000KV | 4 x 7-inch 2-blade open / EMAX ECO II 2807 1300KV |
| Size | 255 wide x 274 long x 233 mm high, propellers inside, with the foam strip round it [CAD] | 330 wide x 351 long x 229 mm high with propellers and scanner [CAD] |
| Battery | 4S LiPo 1800 mAh | 6S Li-ion 4500 mAh (standard) / 6S LiPo 2200 mAh (for wind and cold) |
| Take-off mass with a 211 g phone | 912 g [CAD, with 17 g for wires] | 1,400 g / 1,322 g [CAD, with 17 g for wires] |
| Hover power | 295 W (likely range 245–355) [model] | 277 W / 258 W (±15 %) [model] |
| Hover time, full pack down to 20 % left | 4.3 min [model] | 16.8 / 9.1 min [model] |
| Time in the air before it turns back, still air: the flight the app starts with (the whole fence) | 3.5 min (2.4) [model] | 15.9 min (12.9) / 6.7 min (3.1) [model] |
| Thrust-to-weight, burst | 2.3 [model] | 2.5 / 3.7 [model] |
| Thrust-to-weight the pack can hold with 20 % left | 2.1 [model] | 1.94 / 3.1 [model] |
| Rated wind: mean, gusts | 7, 10 m/s [sim] | 10, 14 m/s / 13, 17 m/s [sim] |
| Lean limit | 35 degrees | 55 degrees |
| Highest place | 4,000 m [model] | 4,300 m with either pack [model] |
| Working distance from the person | 3.5–10 m | 8–50 m |
| Limits kept by the flight controller | 60 m high, 60 m from the start | 110 m high, 150 m from the start |

- Both are over 250 g, so both need FAA registration and Remote ID. A phone-carrying drone under 250 g is not
  possible: the phone alone is 187–211 g.
- Dragon-S is small in size, not in mass. The phone is a quarter of its weight, and four 90 mm propellers
  have to carry it: that is why it hovers at about 300 W, and why a pack lasts minutes, not a quarter of an hour.
- **The drone turns back by itself** when the pack is down to the charge that the way home needs: along its
  own path, slowly, against the rated wind. A flight that stays close and low needs less of it, so the app sets
  the fence and that level together. The times in the table are a hover from a full pack until that moment
  (`ardupilot/README.md`, "The level follows the fence"). The app starts back about half a minute before the
  flight controller would, so that it lands by its own plan: on Dragon-S's starting flight that leaves just
  under 3 minutes of filming after the take-off [sim: 2.8 min], on Dragon-L about 15 (Li-ion).
- **Dragon-S's model came out 156 g heavier than planned**, and the drone with its wires about 170 g: the
  scanner 47 g, the frame 47 g, the guards above the propellers 37 g, the cradle 30 g and small parts 25 g, less
  29 g for the sensor ring that stays off and for lines that are not fully drawn (`hardware/cad/README.md`,
  section 2a). 72 g of that came
  with the changes after the safety review. The guards above the propellers also hold back some of the air: the
  model takes 5 % of the thrust for them, an estimate that nobody has measured. Together that took the hover
  from 246 to 295 W, a minute off every flight, and the thrust it can hold from 2.4 to 2.1 times its weight;
  the rated wind stayed the same in the simulator. A 4S Li-ion pack of 3000 mAh was planned for longer flights
  and was **dropped by the owner on 27 December 2026**: near its end it would hold only 1.2 times the drone's
  weight, and its XT30 plug is rated for 15 A where the hover takes 23 A [model]. More flying time comes from
  more packs.
- **On Dragon-L the Li-ion pack gives the long flights and the LiPo pack the strength.** A Li-ion pack cannot
  deliver high current, so the flight controller holds the motors back before the pack sags too far, and the
  rated wind is lower. Below about 10 °C fly the LiPo pack: at 0 °C the Li-ion pack holds only 1.2 times the
  drone's weight near the end of its charge [model].
- Rated wind is what the app allows. It is 1 m/s under the highest mean wind held in simulated turbulence and
  gusts with 20 % of the pack left. Details: `sizing/README.md`, `sim/README.md`.
- Dragon-L's model came out 32 g over its plan and with half as much drag area again. That costs about half a minute
  and 1 m/s of rated wind. Its LiPo pack is held to 60 A, its plug's rating, which costs another 1 m/s.

## 3. Layout

**Phone under the nose, on a one-axis tilt cradle.**

- *Why under the nose:* the phone and the battery are the two heavy items. Phone low at the front and battery
  high at the back puts the centre of gravity at the centre of thrust, and the lens gets a clear view down to
  straight below.
- *Why tilt only:* a mechanical roll axis needs a clear circle 170 mm across around the phone, which would double
  the leg height. The cradle removes pitch (the large, fast motion), and roll is removed electronically by
  rotating the frame inside the 4:3 sensor area: full 4K near level, about 2.7K at 45 degrees of lean [model].
  Vertical video is a centre crop.
- *Tilting up matters in wind:* to look upwind the drone's nose is down by its lean angle, so the cradle must
  tilt up by the same amount to keep the camera level. Dragon-L leans 29 degrees in a 13 m/s wind [model].
- *Wind-smart framing:* in strong wind the shot planner prefers stations up- or downwind of the person, where
  the lean is pure pitch and nothing is cropped.
- *Vibration:* the cradle hangs on four silicone balls tuned to 12–20 Hz, well below the rotor frequencies
  (about 140 Hz on L, 310 Hz on S at hover). Apple warns that sustained vibration can damage the camera's
  stabiliser, so the app measures vibration with the phone's accelerometer before every flight.
- *Heat:* the phone's back faces the airflow; the app ends the shot and lands on an iOS thermal warning.
- *Landing:* the phone clears the ground at every cradle angle, because a dead app leaves the cradle where it was.

Geometry, clearances, mass table and drawings: `hardware/cad/`.

## 4. Propulsion and power

Chosen from thrust-stand data in `research/propulsion-parts.md`; calculated in `sizing/`.

- Dragon-S hovers at 228 g per motor; Dragon-L at 350 g per motor (330 g on its LiPo pack).
- All packs are under 100 Wh (airline carry-on limit).
- `MOT_BAT_VOLT_MIN` and `MOT_BAT_CURR_MAX` make the flight controller reduce thrust before a pack is
  over-drawn. The wind figures include this limit.
- The flight controller refuses to take off on a part-used pack, because it counts charge from "full".
- The largest unknown is Dragon-S's hover power (ring guards, guards above the propellers, small props): the
  model says 245 to 355 W.
  **Test one motor of each type on a scale before buying the rest.**

## 5. Electronics

| Function | Dragon-S | Dragon-L |
|---|---|---|
| Flight controller + ESC | MicoAir743v2-AIO-45A (10 g) | MicoAir743v2 + 55 A AM32 4-in-1 (24 g) |
| Firmware | stock ArduCopter 4.7 + one small script (section 8) | same |
| GPS + compass | HGLRC M100-5883 | Matek SAM-M10Q-5883 |
| Height + optical flow | MicoAir MTF-02P (6 m) | MicoAir MTF-01P (12 m) |
| Phone link + sensor hub | Dragon Link board (custom) | same board |
| Obstacle sensor | LDROBOT STL-27L scanning LiDAR | same |
| Close-range ring (option) | 7 x VL53L7CX time-of-flight pods | same |
| Cradle servo | KST X08H Plus | same |
| Remote ID | Dronetag BS, one unit moved between the drones | |
| Stop-switch receiver, ExpressLRS 2.4 GHz | RadioMaster RP1 V2 | RadioMaster RP3 V2 |

Port plan (same on both): UART1 link board (MAVLink 2, 460800 baud), UART3 GPS, UART4 flow sensor, UART6 stop-switch receiver, output 5
cradle tilt, outputs 1–4 motors (two-way DShot). Settings and set-up steps: `ardupilot/README.md`.

### 5.1 Dragon Link board (`hardware/pcb/`, firmware `firmware/link/`, contract `dragon-link.md`)

One board per drone, 42 x 44 mm, about 10 g:

- ESP32-S3-MINI-1 module (pre-certified radio): Bluetooth LE to the phone, UART to the flight controller.
- Hub for the seven time-of-flight pods and the scanning LiDAR. It turns their readings into obstacle messages
  for the flight controller and a 360-degree scan for the phone.
- 5 V 3 A supply from the flight battery for the servo, sensors and LiDAR, each behind its own current-limited
  switch, so a stalled servo cannot reset the flight controller.
- It passes MAVLink through unchanged and never sends heartbeats of its own, so the flight controller can tell
  when the app has died.

The first prototype can use a Seeed XIAO ESP32-S3 with the same firmware.

## 6. Obstacles and "come back to me"

A single phone camera sees only where it points, so obstacle handling is layered, and its limits are stated
plainly.

| Layer | Sensor | Covers | Reach | Acts through |
|---|---|---|---|---|
| Line of sight | tracking itself | the straight line to the person is clear whenever the person is visible | to the person | planner: "follow" moves along that line |
| Scanning LiDAR (both drones) | one beam turning 10 times a second | one level plane through the drone: trunks, walls, poles, people. **Not** overhangs, wires or anything above or below that plane | 6 m used in sun, 10 m in dim light. Rated 25 m on white and 10 m on black, in light up to 60 klx [data sheet; measure it in stage 1] | flight controller stops; planner caps the speed |
| Phone depth, front | iPhone LiDAR + depth from the image | camera direction | the planner reckons with 4 m (the phone's LiDAR reaches about 5 m); farther, less certain, from the image | planner |
| Phone depth, rear | selfie camera depth from the image | behind the phone | coarse | planner |
| Retrace | memory of the flown path | the path already flown was clear | whole flight | flight controller (SmartRTL); planner (trail return) |
| Sensor ring (option) | 6 time-of-flight pods around + 1 up, 8 x 8 zones each | all round, 60 degrees tall; above. By day a last-moment net only; of real use indoors and at dusk | **0.2 to 0.5 m in daylight, 0.8 to 2 m in the dark** [maker's data sheet DS13865, page 22]. The planner reckons with 0.3 m and 0.8 m until you have measured it | flight controller stops; planner caps the speed |

Earlier versions of this design counted on the ring for 2.5 to 3.5 m. The maker's data sheet gives a fifth of
that in daylight, so the scanner became standard on both drones and the ring an option (27 December 2026).

**How fast near obstacles.** The speed is capped so the drone can stop inside what its sensors see. Stopping
distance = speed x reaction time + speed squared / (2 x braking). Braking and the flight controller's share of
the reaction time were measured in the simulator: 1.9 m/s² and 0.25 s for Dragon-S, 4.0 m/s² and 0.65 s for
Dragon-L [sim]. A ring reading is up to 0.3 s old by the time the phone's answer to it reaches the flight
controller (0.1 s exposure, the wait for the sensor's turn on its bus, Bluetooth there and back) [model of the
Link firmware's real scheduling code], so the planner reckons with 0.55 s and 0.95 s. It keeps 1.3 m (Dragon-S)
and 2.3 m (Dragon-L) between the drone's centre and anything it sees; the flight controller's own stop sits
0.3 m inside that and should only ever act when the phone has failed. From this formula the cap is 3.3 m/s in
sun and 4 m/s in shade for Dragon-S, 2.8 and 4.9 m/s for Dragon-L. The tracking core flies slower than the cap,
because it also slows for what it has not seen yet. Speeds it really flew in its simulated flights
(`core/README.md`) [sim]:

| "Careful" mode (anything may be nearby) | Dragon-S, sun / dim light | Dragon-L, sun / dim light |
|---|---|---|
| Scanner and phone depth (the camera looks along the way, 1x lens) | 2.6 / 2.6 m/s | 2.2 / 2.5 m/s |
| Scanner alone (0.5x lens, or the camera looks elsewhere) | 1.7 / 2.5 m/s | 1.5 / 2.3 m/s |
| Phone depth alone (the scanner has failed) | 2.3 m/s, only where the camera looks | 1.5 m/s, only where the camera looks |
| Ring alone (the scanner has failed, ring fitted) | holds its place | holds its place |

The app's flights through ArduPilot's simulator gave much the same: 2.7 / 2.7 m/s (Dragon-S) and
2.2 / 2.8 m/s (Dragon-L) with scanner and phone depth, 1.9 / 2.9 and 1.6 / 2.8 m/s with the scanner alone
(`ios/README.md`) [sim].

When the scanner fails in flight the app stops the shot and ends the flight: it retraces its own path or lands.
In its simulated flights it commanded zero speed within 0.5 s and handed over or began to land after 2 to
8 s; where somebody stood in the way home and nothing was close beside the drone, after up to 22 s [sim]. One
case is open: while somebody stands right below the drone it waits for them to step aside, and can meanwhile
drift against what is beside it.

So careful mode follows a walk and a slow jog. When the drone leans into a headwind
its scan plane points at the ground sooner and it sees less far, so a runner gets away from it; it then follows
at its cap. With the wind from behind the leaning plane passes over everything, and with the 0.5x lens there is
no phone depth to fill in: from about 5 m/s of wind (Dragon-S) and 8 m/s (Dragon-L) the drone then stood still
for up to 25 s at a time and fell 10 to 20 m behind a walk [sim]. In wind, careful mode needs the 1x lens. All
of these speeds rest on a model, and stage 5 of the flight tests measures the real stopping distance before
careful mode is used near anything that matters.

In "open field" mode the user has declared the area clear; Dragon-S then flies up to 4 m/s and Dragon-L up to 12 m/s.

**Return to the person:**

1. Person visible: fly along the line of sight, stop at the keep-out radius, descend, land beside them.
2. Person hidden (something is in between): back up along the drone's own path to where they were last seen,
   then follow the path *the person walked* at low height and walking speed, with the sensors stopping it short
   of anything in the way, until they are seen again.
3. Not found within the time limit: retrace to the take-off point and land. With a low battery the app
   comes back to the person and lands beside them; only when it cannot, or when the flight controller's own
   battery level is reached first, does the drone retrace to the take-off point.

**Limits.** Thin branches and wires may not be seen. By day nothing looks up, and nothing looks below the
scanner's plane except the phone's depth sensor in the camera direction. A branch above the drone is not seen,
and something about as high as the drone itself (a hedge, a fence, a parked car) can pass under the beam when
the drone leans. The flight controller's own obstacle stop acts only while
the phone is steering; its automatic returns (phone dead, battery low, fence) retrace the flown path without
looking, and land on the take-off point whoever stands there. So that point and the way from it stay free for
the whole flight. This is not the six-camera obstacle avoidance of commercial drones.

**Other people.** The drone keeps the same circle round everybody its camera has seen as round its owner:
3 m for Dragon-S and 7 m for Dragon-L, plus an allowance for the error of their place. It is meant to stay
out of such a circle, to give way when somebody walks into it, and not to come down inside it. A person
counts from their third picture, for 3 s after they walked out of the picture and for 10 s if they stood
there; the core keeps twelve at a time, those nearest to the drone [sim: `core/README.md`]. This is a net
with wide meshes:

- The camera looks at the owner. Whoever is beside, behind or below the drone has never been in the picture
  and is unknown to it. The scanner sees a person only where they reach into its plane.
- Nothing sees a person below the drone except the height sensor's one narrow beam. Asked for its lowest
  height with somebody right under it, Dragon-S stopped 1 m above their head when they stood in that beam,
  and came down past their head in 20 of 20 simulated flights when they stood 0.3 m beside it [sim]. So every
  shot starts at 2.5 m (Dragon-S) or higher, the app warns when it is asked for less, and it refuses less
  while its camera has seen anybody else in the last 30 s.
- Somebody very near, whose feet are out of the picture, is taken to be farther away than they are.
- An obstacle that is too close comes first. When the drone has drifted into the inner part of its margin
  round an obstacle, it moves away from it at 0.5 m/s at most, also towards somebody inside their circle,
  until the obstacle is out of that inner part; it does not come down while it does. In 1,720 simulated
  flights that way was 0.3 m (Dragon-S) and 0.5 m (Dragon-L) at most, and 1.1 m and 2.1 m from places made
  up to provoke it. With the other order the drone did not leave a corner and drifted into the wall [sim].
- At the edge of the flying area a person's circle comes before the app's fence. Somebody who walks at a
  drone that hovers there pushes it over that edge until it has slipped past them: by up to 0.8 m
  (Dragon-S) and 1.3 m (Dragon-L) [sim]. The flight controller's own fence lies 2 m outside the area (rule
  P15): a push beyond that ends the flight, and the flight controller flies the drone home along its path,
  which can lead over the person who pushed. That case was not flown with the app.

So the rule stays: fly where nobody else is close, and never over people.

## 7. Software

```
 iPhone app (Swift)                         Dragon Link (ESP32-S3)        Flight controller (ArduCopter)
 ┌──────────────────────────────┐  BLE     ┌───────────────────────┐ UART ┌──────────────────────────┐
 │ camera + recording           │◄────────►│ MAVLink bridge        │◄────►│ velocity control (GUIDED)│
 │ person detect / re-identify  │ MAVLink2 │ 7 ToF pods + LiDAR -> │      │ camera-mount stabiliser  │
 │ dragon_core (C++): tracker,  │  + scan  │  obstacle messages    │      │ obstacle stop, fence,    │
 │   shot planner, safety       │          │ servo + sensor power  │      │ returns, failsafes       │
 │ flight plan, voice, gestures │          └───────────────────────┘      │ guard script             │
 └──────────────────────────────┘                                         └──────────────────────────┘
```

- **`core/`** (C++17, C interface): subject tracker (extended Kalman filter on bearing, apparent size and
  optional LiDAR range), shot planner in cylindrical coordinates around the person, obstacle map and path
  finding, hard limits (keep-out radius, ceiling, fence, speed near obstacles). The same code runs on the phone
  and in simulation.
- **`ios/`**: the app. `DragonKit` (flight logic, link, autopilot client) builds and is tested on Linux and
  macOS; the app target adds camera, Vision person detection, speech and the screens.
- **`firmware/link/`**: firmware for the link board, with a hardware-free core that is tested on a PC.
- **`ardupilot/`**: settings, guard script and simulator tests for the flight controller.
- **`sim/`**: real ArduCopter in software-in-the-loop with each drone's physics, wind and gusts.
- **`sizing/`**: the performance model.

Flight-controller interface: GUIDED mode, velocity + yaw-rate setpoints at 20 Hz; cradle through the MAVLink
gimbal protocol to ArduPilot's servo mount, which removes the drone's pitch at 400 Hz while the phone trims the
slow aim from its own motion sensors.

**Shots.** Every shot is a station around the person (distance, height, direction) plus rates: follow, lead,
side, orbit, dronie, rocket, helix, tripod, top-down. A **flight plan** is an ordered list of shots with
durations and triggers, or a path drawn on the map with a camera target, built in the app before take-off and
saved for reuse.

**Who is the owner.** The app compares everybody in the picture with the looks it learned at the start, where
the owner turns round once, every 0.2 s while anybody else is near, and gives the core a score from 0 to 1.
After the owner was out of sight the core takes somebody for them only by that score: from 0.6 on anybody
who can have walked there, below 0.4 nobody, in between only somebody close to the way the owner was on. A
shot in which the drone moves with the owner starts only when the comparison works that day: ten scores in a
row of 0.6 or more for the owner and less than 0.4 for everybody else in the picture. Otherwise the app
offers only *Stay there*, where the drone hovers and the camera follows. None of these thresholds has been
measured with real pictures; the test before the first follow flight is in stage 6 of the flight-test plan.

While the drone follows somebody else by mistake it does not know where its owner is, unless the owner is in
the picture. In 3,000 random simulated flights made to provoke this, somebody else was followed 11 times with
the comparison working (0.5 s typically, 1.6 s at most) and 39 times without any comparison (12 s
typically) [sim].

Where other people keep walking across the owner, the drone can take one of them for the owner for a moment
and change back. In 1,500 simulated flights with one to three such people, and with scores as the app sends
them, whom it followed changed six times or more within ten seconds in 152 flights [sim: `core/README.md`].

The comparison goes mostly by clothes. In the app's simulated flights somebody who differed from the owner only
a third as much as a stranger does walked through the picture while the camera looked elsewhere: Dragon-S went
on with them in 27 of 48 flights and Dragon-L in 3 of 48; with an ordinary stranger neither did
[sim: `ios/README.md`]. Among people dressed like the owner only *Stay there* is the right shot.

**Commands without a remote.**

| Channel | Range | Examples |
|---|---|---|
| Voice through AirPods ("Dragon, ...") | Bluetooth, about 10–30 m | take off, follow me, orbit, photo, come back, land, stop |
| AirPods stem press | same | pause and hover, photo, come back and land |
| Body gestures seen by the camera | while framed, to about 40 m | both arms up: come back and land; arms crossed: stop; one arm up: photo |
| Phone screen | before take-off | plan, checklist, *Ready to fly* |
| Stop switch (pocket radio, ExpressLRS) | well beyond the fence | land now; motors off. Nothing else: its sticks do nothing |

## 8. Safety concept (nobody flies by hand; a stop switch)

Nobody can take over and fly by hand. Safety rests on automatic behaviour in two independent places, and on a
pocket stop switch for the moment when both have failed.

| Event | Phone app / core | Flight controller alone |
|---|---|---|
| Person lost | stop, search, trail return, land | — |
| App crash or Bluetooth loss | — | no command for 1 s: hover; no heartbeat for 3 s: retrace and land. On a walk, where the start is far behind: fly straight to the owner's last place (open country) or land on the spot (among obstacles) |
| Battery low | return to the person and land | low: retrace and land; critical: land now |
| Obstacle close | slow down, re-plan | stop (while the phone steers) |
| Somebody else in or near the way | hold, go round or give way, and say so; not lower than 2.5 m | — |
| Ceiling, distance, keep-out | planner limits | height and radius fence |
| GPS lost near the ground | limit height | guard script changes to the optical-flow sensor |
| Position estimate bad | end the shot | land |
| Landed but motors running (wind) | forced motor stop | guard script stops the motors |
| Phone hot, wind above the rating | end the shot, return, land | — |
| "Stop" or "land" by voice, gesture or AirPods | hover or land at once | — |
| Stop switch: "land now" | sends nothing more until the motors are off | lands on the spot, whatever it was doing [sim: 0.1 to 0.2 s] |
| Stop switch: "motors off" (guarded: only with "land now" on, held for a second) | — | motors stop, also in the air: the drone falls [sim: 0.3 to 0.5 s] |
| Stop-switch radio not heard | on the ground: will not start. In flight: shows it | on the ground: will not arm. In flight: nothing changes |

**Hands and propellers.** A drone with a battery in it can start its motors. So "land now" on the pocket switch
is on whenever a hand is at such a drone: the flight controller refuses to start the motors while it is on [sim].
The order is always the same: handset on, "land now" on, phone into the cradle while the battery is still unplugged, battery in, set-up in
the app, *Ready to fly*, step
back 4 m (Dragon-S) or 9 m (Dragon-L), "land now" off, one turn on the spot so that the app learns the owner's
looks from every side, then the start by voice or with both arms. The app starts
the motors only when it has seen the switch on, then *Ready to fly*, then the switch off, and sees all of the owner at its nearest filming distance (3.5 m
Dragon-S, 8 m Dragon-L) or farther. The one exception is the first hop of a new drone, which the owner starts
from 30 m with the switch in the hand, after a spoken count of ten. After the landing: "land now" on, walk up,
unplug, and only then touch anything else.

A second review flew the flight-controller settings in the simulator and broke them on purpose. It found
three gaps that no setting closes, and they are now closed by a short script inside the flight controller
(`ardupilot/scripts/dragon_guard.lua`) and by rules for the app (`ardupilot/README.md`):

1. After a landing in wind the motors kept running.
2. When GPS was lost the drone did not use its optical-flow sensor and drifted with the wind.
3. The flight controller's obstacle stop acts only on the phone's velocity commands.

**Risks that remain, stated plainly:**

- Voice and gestures can fail at distance or in noise. An app crash cannot be repaired in flight because the
  phone is on the drone; the flight controller then brings the drone back by itself.
- GPS loss above the height sensor's range (4 m on Dragon-S, 9 m on Dragon-L) is a drift with the wind until
  the ground comes into range: 30 to 55 m from 10 m up in a 5 m/s wind, and it can touch down moving
  sideways at up to 3 m/s [sim].
- Automatic returns do not look at obstacles. They retrace the path already flown at 2 m/s, nose first. Only
  when the home point follows the owner in open country is the return a straight line that was never flown,
  at 5 m or higher. On a walk among obstacles a failed phone means a landing on the spot, whatever is
  underneath.
- The stop switch cannot steer. Where it is used, the drone lands or falls.
- Dragon-S's propellers can be reached from below, where the gaps are up to 34 mm and stay open on purpose,
  and a fingertip pressed into a gap of a guard above them can still reach the blades.
- Dragon-L has open 7-inch props, and they cut deeply.
- The drone can take somebody else for its owner, above all when the comparison of looks does not work: poor
  light, similar clothes, a person far away. Then it follows them, and its circle guards them and not the
  owner. Where people walk across the owner it can change between them and the owner several times within
  seconds, and somebody dressed like the owner was followed in more than half of Dragon-S's simulated flights
  made to try that.
- Nothing on either drone sees a person below it, apart from one narrow beam, and nobody who was never in
  the camera's picture is known to it. A drone asked to fly lower than head height can come down on
  somebody.
- Either drone can fall on a person. A battery that is pierced, crushed or shorted can burn. Nothing sees what
  is above the drone unless the upward short-range sensor is built in (`hardware/cad/README.md`, section 7).
- For the first flights, have someone beside you who builds and flies ArduPilot multirotors.

## 9. Flying legally in the US (summary)

Register as a recreational flyer and pass TRUST; mark both drones; fly with the Remote ID module (a self-built
one does not qualify); keep the drone in sight; stay under 400 ft above the ground beneath it; fly in daylight
only (the drones carry no lights); never fly over people or moving vehicles; check airspace before each flight
(LAANC where needed); no National Parks, wilderness areas or the Las Vegas Strip. Full report with sources:
`research/us-regulations.md`.

The safety guidelines that recreational flyers must follow ask that automatic flight can be overridden at all
times. The stop switch is this drone's override when the phone has failed, so keep the handset in your hand.
Whether a switch that can only land the drone is enough is for the organisation whose guidelines you fly
under to say; the research suggests which one fits a solo flyer.

How the app keeps to the 400 ft (122 m) rule, and where it cannot: it holds the drone at most 60 m (Dragon-L)
or 8 m (Dragon-S) above your feet, and at most 105 m or 55 m above the take-off point. That covers slopes. It
does not know the ground under the drone. **At a cliff or canyon rim, a drone that flies out past the edge is
as high above the ground as the drop below it.** Keep it on your side of the edge, or lower the height limit
in the app before you start.

## 10. Bill of materials

Part-by-part list with prices and sources: `BOM.md`. A 25 % tariff on drone parts starts on 9 February 2027,
so order before then.

## 11. What each claim rests on

| Question | Method | Status |
|---|---|---|
| Hover power, flight time, thrust, wind limits | performance model on thrust-stand data (`sizing/`), 23 automatic checks | done [model]; reviewed independently, battery limits corrected |
| Does real ArduPilot hold position in wind with these physics and battery limits? | simulator sweeps with turbulence and gusts (`sim/`) | done [sim] |
| Does the flight controller do the right thing when the phone dies, the battery runs low, GPS drops, a wall is ahead? | simulator flights of the real settings and guard script (`ardupilot/tests/`), run on every change | done [sim]; reviewed independently |
| Does tracking keep the person framed (walk, run, hike, hidden behind things, gusts)? | closed-loop simulation of `core` | `core/README.md` |
| Does it keep away from other people, and does it follow the right person? | the same simulation, with passers-by and with assumed scores for the comparison of looks; two independent reads that tried to break the rules | `core/README.md` [sim]. People outside the picture and below the drone are not covered. Whether the phone can tell people apart has not been measured |
| Link board logic: bridge, sensor fusion, LiDAR filter, power sequencing | tests on a PC, and flights through simulated ArduPilot | `firmware/link/README.md` |
| Link board circuit | electrical and design-rule checks in KiCad | `hardware/pcb/README.md` |
| Frame strength, clearances, balance | CAD checks and stress tests | `hardware/cad/README.md` |
| App logic | unit tests on Linux and macOS; flights through simulated ArduPilot | `ios/README.md` |
| Real thrust, mass, vibration, sensor range in sunlight, link delay | bench tests after parts arrive | not started |
| Flight | staged flight-test plan (`flight-test-plan.md`) | not started |
