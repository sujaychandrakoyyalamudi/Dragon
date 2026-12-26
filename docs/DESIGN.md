# Dragon — system design

Two home-built quadcopters that carry an uncased iPhone Pro. The phone is the
only camera and does the tracking, shot planning and obstacle mapping; a small
flight controller keeps the aircraft stable and safe. There is no handheld
remote: the pilot commands by voice, AirPods buttons and body gestures.

Evidence level is marked throughout: **[sim]** simulated here, **[model]**
calculated, **[est]** estimate, **[src]** from a cited source. Nothing has been
built or flown yet.

## 1. Requirements and how the design answers them

| Requirement (owner's words, condensed) | Design answer |
|---|---|
| iPhone is the camera and the brain; no case, no extra phone weight | Phone rides in a clamp-by-the-ends cradle; all vision and planning run on it; flight controller only flies |
| Small drone for tight spaces and near people, small battery | **Dragon-S**: 90 mm props inside ring guards, 216 mm square, low speed, 4S pack |
| Big drone for high wind and height | **Dragon-L**: open 7-inch props, 6S, holds 15 m/s with 20 m/s gusts [model] |
| Follows and films me from many angles | Subject tracker + shot planner (`core/`), tilt cradle, electronic horizon levelling |
| No remote; AI tracking only; gestures and voice via AirPods | Section 7. A receiver port stays free in case a remote is wanted later |
| I can plan a flight path and it flies it | Flight-plan editor in the app: a timeline of shots and map waypoints (section 7) |
| Finds a way round obstacles and comes back to me | Proximity ring + phone depth + retrace-my-path return (section 6) |
| Small, light, low-power electronics; open source where possible | One H743 flight controller + one small custom link board per drone; ArduPilot |
| US rules | Section 9 and `research/us-regulations.md` |
| Order parts online, assemble and solder at home; budget $900–1,500 | Section 10 |

## 2. The two aircraft

| | Dragon-S | Dragon-L |
|---|---|---|
| Role | close, low, slow; trails, courtyards, indoor-size spaces | wind, height, wide scenery |
| Props / motors | 4 x 90 mm 3-blade in ring guards / EMAX ECO II 2004 3000KV | 4 x 7-inch 2-blade open / EMAX ECO II 2807 1300KV |
| Size (props included) | 216 x 216 x 150 mm [est] | 390 x 390 x 150 mm; body 60 mm wide [est] |
| Battery (main / second) | 4S Li-ion 3000 mAh / 4S LiPo 1300 mAh | 6S Li-ion 4500 mAh / 6S LiPo 2200 mAh |
| Take-off mass with 211 g phone | 701 g / 656 g [model] | 1,260 g / 1,174 g [model] |
| Hover time | 10.7 min / 5.2 min [model] | 19.5 min / 10.7 min [model] |
| Thrust-to-weight (burst) | 2.3 / 3.3 [model] | 3.1 / 4.8 [model] |
| Design wind | 8 m/s (model limit 11.7) | 15 m/s steady, 20 m/s gusts (model limit 20.1) |
| Working distance from the person | 3.5–10 m | 8–50 m |
| Lean limit | 30 degrees | 45 degrees |

Both are over 250 g, so both need FAA registration and Remote ID; a sub-250 g
phone-carrying drone is not achievable (the phone alone is 187–211 g).

Dragon-S is small in size, not in mass: the phone is 30 % of its weight, which
is why it hovers at about 190 W. Details and sensitivities: `sizing/README.md`.

## 3. Layout

**Phone under the nose, on a one-axis tilt cradle.**

- *Why under the nose:* the phone and the battery are the two heavy items.
  Phone low at the front and battery high at the back puts the centre of
  gravity at the centre of thrust, and the lens gets an unobstructed view from
  20 degrees up to straight down.
- *Why landscape with the lens low:* the lens then sits about 100 mm below the
  prop plane, so props stay out of the main lens's frame until the nose is
  27 degrees below the camera axis [model]; the ultra-wide is clean when the
  camera looks at least 10 degrees down.
- *Why tilt only:* a mechanical roll axis needs a clear circle 170 mm across
  around the phone, which would double the leg height. Instead the cradle
  removes pitch (the large, fast motion), and roll is removed electronically by
  rotating the frame inside the 4:3 sensor area: full 4K near level, about 2.7K
  at 45 degrees of lean [model]. Vertical video is a centre crop.
- *Wind-smart framing:* in strong wind the shot planner prefers stations up- or
  downwind of the person, where the lean is pure pitch and nothing is cropped.
- *Vibration:* the cradle hangs on four silicone balls tuned to 12–20 Hz, well
  below rotor frequencies (134 Hz on L, 268 Hz on S at hover). Apple warns that
  sustained vibration can damage the camera's stabiliser, so the app also
  measures vibration with the phone's accelerometer before every flight.
- *Heat:* the phone's back faces the airflow; the app ends the shot and lands on
  an iOS thermal warning.

Geometry and CAD: `hardware/cad/`.

## 4. Propulsion and power

Chosen from thrust-stand data in `research/propulsion-parts.md`.

- Dragon-S hovers at 175 g per motor; Dragon-L at 315 g per motor.
- Li-ion packs double flight time but limit burst thrust (pack sag); LiPo packs
  give the control authority for gusty days and for altitude.
- All packs are under 100 Wh (airline carry-on limit).
- `MOT_BAT_CURR_MAX` is set to each pack's rating so Li-ion cells are never
  over-drawn.

## 5. Electronics

| Function | Dragon-S | Dragon-L |
|---|---|---|
| Flight controller + ESC | MicoAir743v2-AIO-45A (10 g) | MicoAir743v2 + 55 A AM32 4-in-1 (24 g) |
| Firmware | ArduCopter (H743 needed for the camera-mount driver) | same |
| GPS + compass | HGLRC M100-5883 | Matek SAM-M10Q-5883 |
| Height + optical flow | MicoAir MTF-02P (6 m) | MicoAir MTF-01P (12 m) |
| Phone link + sensors hub | Dragon Link board (custom, section 5.1) | same board |
| Obstacle sensors | 7 x VL53L7CX multizone time-of-flight | same |
| Cradle servo | KST X08H Plus | same |
| Remote ID | Dronetag BS, one unit moved between drones | |
| RC receiver | none (UART6 pads left free) | none |

Port plan (same on both): UART1 link board (MAVLink 2, 460800), UART3 GPS,
UART4 flow sensor, output 5 cradle tilt, outputs 1–4 motors (bidirectional
DShot). Full table and first-power-up checklist:
`research/avionics-and-prior-art.md` section 9.

### 5.1 Dragon Link board (custom PCB, `hardware/pcb/`, firmware `firmware/link/`)

One small board per drone, about 40 x 28 mm, 6 g [est]:

- ESP32-S3-MINI-1 module (pre-certified radio): Bluetooth LE to the phone,
  UART to the flight controller, optional USB-C Ethernet to the phone later.
- Hub for the seven time-of-flight sensors (I2C, one enable line each).
- 5 V 3 A regulator from the flight battery for the cradle servo and sensors,
  so a stalled servo cannot brown out the flight controller.
- It is a transparent MAVLink bridge. It never sends ground-station heartbeats,
  so the flight controller can tell when the app has died.

The first prototype can use a Seeed XIAO ESP32-S3 and bought sensor breakouts
with the same firmware; the PCB only removes wiring and weight.

## 6. Obstacles and "come back to me"

A single phone camera sees only where it points, so obstacle handling is
layered, and its limits are stated plainly.

| Layer | Sensor | Covers | Range | Acts through |
|---|---|---|---|---|
| Line of sight | tracking itself | the straight line to the person is clear whenever the person is visible | to the person | planner: "follow" moves along that line |
| Proximity ring | 6 x VL53L7CX around + 1 up | all round in the horizontal plane, 60 degrees tall; above | about 3 m, less in direct sun | flight controller stops or slides (ArduPilot avoidance); planner slows |
| Phone depth, front | iPhone LiDAR + depth-from-image | camera direction | 5 m LiDAR; farther, less certain, from image depth | planner; obstacle messages to flight controller |
| Phone depth, rear | selfie camera depth-from-image | behind the phone (direction of travel when leading) | coarse | planner |
| Retrace | flown path memory | the path already flown is known to be clear | whole flight | SmartRTL in the flight controller; trail return in the planner |

Return to the person:

1. Person visible: fly straight along the line of sight, stop at the keep-out
   radius, descend, land beside them.
2. Person hidden (something is in between): back up along the drone's own path
   to where they were last seen, then follow the path *the person walked* at
   low height and walking speed, with the proximity ring stopping it short of
   anything in the way, until they are seen again.
3. Not found within the time limit, or battery low: retrace to the take-off
   point and land (SmartRTL).

Limits: thin branches and wires may not be seen; the ring's range allows about
2 m/s on Dragon-S and 3 m/s on Dragon-L when flying sideways or among
obstacles; in open air Dragon-L may fly faster. This is not the six-camera
obstacle avoidance of commercial drones.

## 7. Software

```
 iPhone app (Swift)                         Dragon Link (ESP32-S3)        Flight controller (ArduCopter)
 ┌──────────────────────────────┐  BLE     ┌───────────────────────┐ UART ┌──────────────────────────┐
 │ camera + recording           │◄────────►│ MAVLink bridge        │◄────►│ GUIDED velocity control  │
 │ person detect / re-identify  │ MAVLink2 │ 7 ToF sensors ->      │      │ camera-mount stabiliser  │
 │ dragon_core (C++): tracker,  │          │  OBSTACLE_DISTANCE    │      │ avoidance, fence, SmartRTL│
 │   shot planner, safety       │          │ servo + sensor power  │      │ failsafes, Remote ID out │
 │ flight plan, voice, gestures │          └───────────────────────┘      └──────────────────────────┘
 └──────────────────────────────┘
```

- **`core/`** (C++17, C ABI): subject tracker (extended Kalman filter fusing
  bearing, apparent size and optional LiDAR range), shot planner in
  cylindrical coordinates around the person, hard safety barriers (keep-out
  radius, ceiling, geofence). Identical code on the phone and in simulation.
- **`ios/`**: app. Capture with AVFoundation; people and body pose with Vision;
  Bluetooth with CoreBluetooth; on-device speech; MAVLink via the official C
  headers.
- **`firmware/link/`**: ESP-IDF firmware for the link board.
- **`sim/`**: real ArduCopter in software-in-the-loop with each drone's physics,
  wind and gusts; the same `core` flies it.

Flight-controller interface: GUIDED mode, `SET_POSITION_TARGET_LOCAL_NED`
(velocity + yaw rate) at 20 Hz; cradle through the MAVLink gimbal protocol to
ArduPilot's servo mount, which removes vehicle pitch at 400 Hz while the phone
trims the slow aim from its own motion sensors.

**Shots.** Every shot is a station around the person (distance, height,
azimuth) plus rates: follow, lead, side, orbit, dronie, rocket, helix, tripod,
top-down. **Flight plan** = ordered list of shots with durations and triggers,
or a path drawn on the map with a camera target, built in the app before
take-off and saved for reuse.

**Commands without a remote.**

| Channel | Range | Examples |
|---|---|---|
| Voice through AirPods ("Dragon, ...") | Bluetooth, about 10–30 m | take off, follow me, orbit, photo, come back, land, stop |
| AirPods stem press (media keys) | same | pause/hover, photo, come back and land |
| Body gestures seen by the camera | while framed, to about 40 m | both arms up: come back and land; arms crossed: stop; one arm up: photo |
| Phone screen | before take-off | plan, checklist, countdown start |

## 8. Safety concept (no manual override)

Without a remote there is no stick-and-switch override. Safety therefore rests
on automatic behaviour, in two independent places:

| Event | Phone app / core | Flight controller alone |
|---|---|---|
| Person lost | stop, search, trail return, land | — |
| App crash or Bluetooth loss | — | no setpoints for 1 s: stop; no heartbeat for 3 s: SmartRTL, then land |
| Battery low | return to person and land | low: SmartRTL; critical: land |
| Obstacle close | slow / re-plan | stop or slide |
| Ceiling, distance, keep-out | planner barriers | altitude and radius fence |
| Position estimate bad | end shot | EKF failsafe: land |
| Phone hot | end shot, land | — |
| Wind above limit | return and land | — |
| Voice/gesture/AirPods "stop" or "land" | hover or land at once | — |

Residual risks, stated plainly: voice and gestures can fail at distance or in
noise; an app crash cannot be recovered in flight because the phone is on the
drone; Dragon-L has open 7-inch props. The design leaves the receiver port and
firmware settings in place so a pocket radio controller can be added for about
$85 without redesign. First flights should be made tethered or in a large empty
field, with the Mac as a monitoring station.

## 9. Flying legally in the US (summary)

Register as a recreational flyer and pass TRUST; mark both drones; fly the
Remote ID module (a self-built one does not qualify); keep the drone in sight;
stay under 400 ft above the ground beneath it (the app caps height at 110 m
above take-off and limits height above the person); never fly over people or
moving vehicles; check airspace before each flight (LAANC where needed); no
National Parks, wilderness areas or the Las Vegas Strip. Full report with
sources: `research/us-regulations.md`.

## 10. Bill of materials (summary)

| | Dragon-S | Dragon-L | Shared |
|---|--:|--:|--:|
| Motors, props, frame material, cradle | about $115 | about $180 | |
| Electronics (FC, GPS, flow, servo, link board) | about $215 | about $285 | |
| Obstacle sensors (7) | about $90 | about $90 | |
| Batteries (main + second) | about $73 | about $78 | |
| Remote ID module | | | $89 |
| Charger, USB-C supply, adapters, bag | | | about $100 |

About $1,300 for both [est], inside the $900–1,500 budget; a 25 % tariff on
drone parts starts on 9 February 2027, so order before then. Part-by-part lists
with sources: `research/propulsion-parts.md` section 12 and
`research/avionics-and-prior-art.md` section 8.

## 11. Verification

| Question | Method | Status |
|---|---|---|
| Hover power, flight time, wind limits | sizing model on bench data | done [model] |
| Does real ArduPilot hold position in wind with these physics? | SITL sweeps with turbulence and gusts | `sim/README.md` |
| Does tracking keep the person framed (walk, run, hike, occlusion, gusts)? | closed-loop simulation of `core` | `core/README.md` |
| Same, through real ArduPilot | SITL + `core` | planned |
| Obstacle stop, trail return | SITL proximity scenarios | planned |
| Frame strength, clearances, balance | CAD checks and stress tests | `hardware/cad/README.md` |
| App builds and unit tests pass | GitHub Actions on a Mac runner | `ios/README.md` |
| Real thrust, mass, vibration, link latency | bench tests after parts arrive | not started |
| Flight | staged flight-test plan | not started |
