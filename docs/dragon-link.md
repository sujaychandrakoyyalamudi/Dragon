# Dragon Link — board definition and phone protocol

Dragon Link is the only custom electronics on the drones: a small board with an
ESP32-S3 that (1) carries MAVLink between the iPhone (Bluetooth LE) and the
flight controller (UART), (2) reads a 360-degree scanning LiDAR, standard on both
drones, and an optional ring of time-of-flight obstacle sensors and turns them
into obstacle messages, and (3) makes clean 5 V for the cradle servo and the
LiDAR and 3.3 V for the sensors.

This file is the contract between the firmware (`firmware/link/`), the circuit
board (`hardware/pcb/`) and the iOS app (`ios/`). Binary layouts live in one C
header, `firmware/link/include/dragon_link_protocol.h`, which the app compiles
too; where this text and the header disagree, the header wins and this text
must be fixed.

## 1. Hardware

```
 battery (4S-6S) ─ fuse ─ reverse block ─► 5.0 V 3 A buck ─┬─► limit switch ─► servo header (5 V)
                                                           ├─► limit switch ─► LiDAR connector (5 V)
                                                           │
 USB-C 5 V (bench power, flash, logs) ──────────────► OR ──┴─► 3.3 V 2 A buck ─┬─► ESP32-S3-MINI-1 + I2C mux
                                                                               └─► limit switch ─► 7 sensor ports + 1 spare
 flight controller UART1 (460800 8N1) ◄─────────────────────────────────────────► ESP32-S3
```

| Item | Choice | Why |
|---|---|---|
| MCU | ESP32-S3-MINI-1 (N8), PCB antenna | pre-certified radio, BLE 5, native USB, two cores |
| Sensor hub | TCA9548A I2C mux, one channel per sensor | sensors keep their default address; 4-wire cables; a shorted cable cannot hang the others |
| Scanning LiDAR | LDROBOT STL-27L (LD19 / STL-19P also work): 360 degrees in one plane, 10 turns/s, one-way UART at 921600 (230400), 5 V 0.3 A, 46 g | the drone's eyes: sees walls, trunks and poles 6 m away in the sun and 10 m in dim light (planning values). It does not see overhangs, thin branches or wires |
| Sensor ring (option) | 7 x ST VL53L7CX (8x8 zones, 60 x 60 degree view), 6 around + 1 up, about 1 g each | a last net close to the drone, tall where the LiDAR sees one plane only. **Reach 0.25 to 0.5 m on a dull day, 0.75 to 2 m in the dark** (section 4) |
| Sensor cable | JST-SH 4-pin, order GND, 3V3, SDA, SCL (Qwiic compatible) | bought breakouts plug in directly |
| Servo power | 5.0 V 3 A from the flight battery, through a current-limited switch | a stalled or shorted servo cannot brown out the flight controller or this board |
| Sensor power | 3.3 V through a second current-limited switch | a shorted sensor cable cannot take the radio down |
| Input | 10–26 V (4S–6S), 28 V at most; short spikes are clamped | a full 6S pack is 25.2 V; braking spikes on 6S reach about 33 V for milliseconds (simulated) |
| Size | 42 x 44 mm, 1.0 mm thick, four M2 holes on a 25.5 mm square, about 10 g; the antenna overhangs one short edge by 5 mm | the 25.5 mm hole pattern stacks on FPV hardware; nine sensor sockets, USB-C and the radio module set the outline |

### Pin map

| Function | Dragon Link v1 (ESP32-S3-MINI-1) | Prototype (Seeed XIAO ESP32-S3) |
|---|---|---|
| UART to flight controller: TX / RX | GPIO17 / GPIO18 | D6 GPIO43 / D7 GPIO44 |
| I2C to mux: SDA / SCL | GPIO8 / GPIO9 | D4 GPIO5 / D5 GPIO6 |
| Mux reset (active low) | GPIO10 | D3 GPIO4 |
| Servo 5 V switch fault (low = fault) | GPIO11 | not fitted |
| Sensor 3.3 V switch enable (high = on) | GPIO12 | not fitted (always on) |
| Sensor 3.3 V switch fault (low = fault) | GPIO13 | not fitted |
| LiDAR 5 V switch enable (high = on) | GPIO14 | not fitted (XIAO 5 V pin) |
| LiDAR data in (UART2 RX) | GPIO15 | D1 GPIO2 |
| LiDAR motor PWM out (optional) | GPIO16 | D0 GPIO1 |
| Status LED | RGB, active low: GPIO5 red, GPIO6 green, GPIO7 blue | GPIO21, single LED, active low (blink codes only) |
| Pair / boot button | GPIO0 | BOOT button, GPIO0 |
| USB D- / D+ | GPIO19 / GPIO20 | on-board USB-C |
| UART0 test pads (start-up messages of the chip's ROM only; the console is on USB) | GPIO43 / GPIO44 | — |

Flight-controller cable: TX, RX and GND only. The board is powered from the
battery; the flight controller's 5 V pin is not connected.

Mux channels 0–5 are the ring, clockwise seen from above, starting at the nose
(0 = front, 1 = front-right, 2 = rear-right, 3 = rear, 4 = rear-left,
5 = front-left); channel 6 looks up; channel 7 is spare. Exact position and
direction of each sensor are a per-airframe table in the firmware
(`layouts/`), taken from the CAD (`hardware/cad/README.md`, section 2(d)). INFO
marks a table as provisional while its frame is being changed. Boards that hang upside
down, the four corner sensors of Dragon-S, get their grids turned by half a turn
as soon as the firmware has read them.

**The four corner boards (1, 2, 4, 5) stand on a corner**: they are turned by 45
degrees about their line of sight, clockwise looking out (`roll_cdeg` 4500), so that
the views of neighbours overlap at the drone's height. **The rows of their grids
are therefore not level**: the zone in row 0, column 0 looks highest. Whoever uses
a grid has to calculate each zone's direction with the formula in
`dragon_link_protocol.h`, roll included.

**A drone without a ring** needs one setting, once: `ring off` and `save` on the
USB console, or the CONFIG command `DL_OP_RING` with 0. STATUS then says
`sensors_fitted` 0 and INFO shows no enabled sensor; the app takes the ring's reach
as 0. No fault is reported for the empty ports. A new board expects a ring.

Sensor pod board: VL53L7CX, decoupling, 2.2 k pull-ups on SDA and SCL, one
JST-SH socket; about 13 x 11 mm.

## 2. Bluetooth LE

- Role: peripheral. Name `Dragon-S-xxxx` or `Dragon-L-xxxx` (last two bytes of
  the address). One central at a time.
- Security: LE Secure Connections with bonding and a six-digit passkey
  (created at first boot, shown on the USB console, written on a label). Every
  characteristic needs an encrypted, authenticated link. New phones can bond
  only for two minutes after the pair button was held for 2 s with the drone
  disarmed; a new bond or arming closes the window early. (Not "held at
  power-up": GPIO0 held low at that moment starts the chip's flash loader.)
- Connection: 15 ms interval, no latency, 2 s supervision timeout, 2M PHY and
  long packets when the phone accepts them.

| Service / characteristic | UUID | Properties | Content |
|---|---|---|---|
| Nordic UART service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | | |
| RX | `6E400002-…` | write, write without response | phone to drone: MAVLink 2 byte stream |
| TX | `6E400003-…` | notify | drone to phone: MAVLink 2 byte stream |
| Dragon Link service | `D7A60001-5C0F-4E3B-9A51-D2A6000C0DE5` | | |
| STATUS | `D7A60002-…` | read, notify (2 Hz) | `dl_status_t` |
| RANGES | `D7A60003-…` | notify (one per sensor per cycle) | `dl_ranges_t`: 8x8 distances in mm |
| CONFIG | `D7A60004-…` | write with response | `dl_config_cmd_t`: opcode + payload |
| INFO | `D7A60005-…` | read | `dl_info_t`: protocol and firmware version, airframe, layout |
| SCAN | `D7A60006-…` | notify (one per LiDAR turn, 10 Hz) | header + one byte per bin: nearest distance in 5 cm steps, clockwise from the nose (0 = nothing seen, 255 = 12.75 m or more). Bins are 2 degrees wide (192 bytes in all), or 3 degrees (132 bytes) if the phone's notifications are too short for that |

Stream rules:

- Phone writes may split or merge MAVLink frames anywhere. The bridge
  reassembles them and only ever puts whole frames on the UART.
- Notifications carry whole frames, as many as fit; a frame is split only if it
  is longer than one notification.
- The bridge forwards every well-formed frame both ways without changing it,
  including signed frames and message ids it does not know.
- When Bluetooth cannot keep up, the bridge keeps only the newest frame of each
  high-rate telemetry message (attitude, position and similar) and never drops
  acknowledgements, parameters, status text or mission traffic unless its
  buffer is completely full; every drop is counted in STATUS.

## 3. MAVLink identities and the heartbeat rule

| Party | System id | Component id | Heartbeat |
|---|---|---|---|
| Flight controller | 1 | 1 | yes |
| iPhone app | 255 | 190 | 1 Hz, type GCS |
| Dragon Link | same as flight controller | 196 (obstacle avoidance) | 1 Hz to the flight controller only, type onboard controller |
| Mac monitor (optional, Wi-Fi) | 254 | 190 | 1 Hz |

**The bridge never originates a frame with the phone's system id.** ArduPilot's
ground-station failsafe watches heartbeats from system 255 only, so if the app
or the Bluetooth link dies the flight controller notices within its timeout
even though the bridge is still alive. This property has a simulator test.

The bridge cannot sign its own frames, so MAVLink signing must stay off in the
flight controller; with a signing key it would ignore the obstacle messages.

## 4. Obstacle messages

**The scanning LiDAR** turns ten times per second. The firmware checks each
packet's CRC, removes noise (intensity and consistency filter: in bright light this
sensor family reports false close returns), keeps the nearest return per 2-degree
bin for each turn, and sends the bins to the phone as one SCAN notification per
turn. The nearest return of each 45-degree sector goes to the flight controller.

**The ring**, if fitted: its sensors measure at the ranging rate (10 Hz default),
each on its own clock. For every new 8x8 grid the firmware:

1. drops invalid zones and zones in that sensor's mask (zones that see the
   airframe or the props);
2. turns each remaining zone into a point in the body frame (x forward, y
   right, z down) using the sensor's position and direction;
3. sends the raw grid to the phone at once, as one RANGES notification.

Every 30 ms the flight controller gets a set of messages made from the newest turn
of the LiDAR and the newest grid of every sensor: for each of ArduPilot's 8 x 5
boundary faces that has points, the nearest point as `OBSTACLE_DISTANCE_3D` (frame
`MAV_FRAME_BODY_FRD`, the same `time_boot_ms` for the whole set), and the nearest
upward distance as `DISTANCE_SENSOR` with orientation 24
(`MAV_SENSOR_ROTATION_PITCH_90`, up). ArduPilot keeps the nearest point per face,
so LiDAR and ring add up. With many obstacles in the ring's view a set is long; then
the sets follow each other more slowly, up to 50 ms, with a LiDAR as well up to
70 ms, so that they never take more than half of the serial line.

**Age of the readings when they reach the flight controller** (simulated with the
real scheduling code, `firmware/link/tests/test_latency.c`):

| | typical | worst |
|---|---|---|
| LiDAR alone, straight ahead | 74 ms | 90 ms |
| LiDAR alone, oldest direction | 125 ms | 141 ms |
| ring, from the start of the 100 ms exposure | 139 to 162 ms | 197 to 225 ms |
| ring and LiDAR, obstacles all round | 179 ms | 255 ms |

Speed limits near obstacles have to allow for this on top of the flight
controller's own reaction time.

**Reach of the ring** (ST's data sheet DS13865 Rev 8, page 22: 8x8 zones, 15 Hz, a
target that fills the view, seen in 90 % of the pictures; typical, in brackets the
lowest value):

| Target | Dark, inner zones | corner zones | 5,000 lux (dull day), inner | corner |
|---|---|---|---|---|
| white, 88 % | 2.0 m (1.7) | 1.9 m (1.1) | 0.5 m (0.4) | 0.5 m (0.4) |
| light grey, 54 % | 1.6 m (1.5) | 1.6 m (1.1) | 0.4 m (0.4) | 0.4 m (0.4) |
| grey, 17 % | 0.8 m (0.7) | 0.75 m (0.45) | 0.35 m (0.25) | 0.25 m (0.2) |

**Planning values until the owner has measured his own: 0.3 m by day, 0.8 m in dim
light.** How to measure them with `ranging show`, and where the ring is blind:
`firmware/link/README.md`, section 6. `range_max_mm` in INFO (3500) is only the limit
beyond which readings are thrown away, not a reach.

Details of the sets that matter to the flight controller:

- The top sensor feeds only the upward distance, not the faces.
- Where the nearest point of a middle face lies below the drone's centre, the
  nearest one above it is sent as well: near the ground ArduPilot discards the
  first as ground (`PRX_IGN_GND`), and with it the only news of a wall behind. If
  the two differ by less than 2 cm, only the one above is sent.
- While disarmed, points below the drone's centre are left out. A ring sees the
  ground less than 0.4 m away then, and ArduPilot does not arm with anything within
  0.6 m.
- Every set ends with one more `OBSTACLE_DISTANCE_3D`, whose point lies
  outside the distance limits stated in the message. ArduPilot ignores the
  point but counts the message as a sign of life and starts using the points
  before it. So when no sensor and no LiDAR bin sees anything, this one message
  is still sent every 30 ms; without it "nothing in view" would look like "no
  data" and block arming with "PRX1: No Data".
- While disarmed, nothing at all is sent if the configured LiDAR or a fitted sensor
  does not work (`DL_FLAG_PRX_HELD` in STATUS). ArduPilot then refuses to arm. It
  also does so when neither LiDAR nor ring is configured. In flight, whatever still
  works keeps reporting.

**The flight controller gives no warning when these messages stop in flight:**
its avoidance forgets the last obstacles after 1 to 2 seconds and then does
nothing, without a failsafe or a text. **Without a ring that happens whenever the
LiDAR fails.** The app must watch the age of SCAN and RANGES itself and treat
anything older than 0.5 s as blind.

The LiDAR's 5 V is switched on 2 s after the board starts, so that the LiDAR
never spins up during the servo's power-up move. It has 5 s to send good
packets (the maker allows 3 s for reaching its speed); a running one may be
silent for 2 s. After that it is switched off for 5 s and tried again, three
times at most, never while the servo's switch reports an overload. Then it stays
off and STATUS shows fault 11.

The flight controller uses these for its own stop-or-slide avoidance
(`PRX1_TYPE = 2`); the phone uses the LiDAR's bins and the grids, together with its
own depth camera, for planning.

An overload of the servo's 5 V switch (stalled or blocked cradle servo) is
reported at once: `DL_FLAG_SERVO_FAULT` and fault 8 stay set for 2 s after it
ended, and `servo_faults` counts every one, however short. The board cannot stop
the servo, which takes its orders from the flight controller; the app must move
the cradle back.

## 5. Optional Wi-Fi monitor link (off by default)

On request from the app, or by a console command, the board also opens a Wi-Fi
access point and relays MAVLink over UDP (port 14550) so a laptop running
QGroundControl can watch a test flight and send Land or Brake. It is switched
off for normal flying because Wi-Fi and Bluetooth share one radio.

The flight controller obeys any system id, so the bridge filters what comes in
over Wi-Fi. Only this passes:

- `HEARTBEAT`, `PARAM_REQUEST_READ`, `PARAM_REQUEST_LIST`;
- a change of flight mode to LAND (9) or BRAKE (17), as `SET_MODE` or as
  `MAV_CMD_DO_SET_MODE` in a `COMMAND_LONG` or `COMMAND_INT`;
- `REQUEST_DATA_STREAM` and `MAV_CMD_SET_MESSAGE_INTERVAL`, but only until a
  phone has connected for the first time since power-up: both share one serial
  port, so a laptop would change the phone's message rates.

Everything else is dropped and counted, for example arming, disarming, parameter
changes and missions. Everything with system id 255 is dropped too, because it
would hide a dead phone from the failsafe. That is QGroundControl's default, so
**the laptop must be set to system id 254**; until then STATUS shows
`DL_FLAG_LAPTOP_ID` and the USB console says so. At most 64 frames per second
pass, so a laptop cannot hold up the obstacle messages.

## 6. Status LED

| Pattern | Meaning |
|---|---|
| slow blue blink | advertising, no phone |
| fast blue blink | pairing window open (two minutes) |
| green | phone connected, flight controller heard |
| yellow | phone connected, flight controller silent |
| red blinks, then a pause | fault; the number of blinks says which: 1–7 = sensor on mux channel 0–6, 8 = servo's 5 V switch overloaded, 9 = sensors' 3.3 V switch overloaded, 10 = spare sensor channel, 11 = LiDAR silent |
