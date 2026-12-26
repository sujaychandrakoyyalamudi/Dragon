# Dragon Link — board definition and phone protocol

Dragon Link is the only custom electronics on the drones: a small board with an
ESP32-S3 that (1) carries MAVLink between the iPhone (Bluetooth LE) and the
flight controller (UART), (2) reads the ring of time-of-flight obstacle sensors
(and an optional 360-degree scanning LiDAR) and turns them into obstacle
messages, and (3) makes clean 5 V for the cradle servo and the LiDAR and 3.3 V
for the sensors.

This file is the contract between the firmware (`firmware/link/`), the circuit
board (`hardware/pcb/`) and the iOS app (`ios/`). Binary layouts live in one C
header, `firmware/link/include/dragon_link_protocol.h`, which the app compiles
too; where this text and the header disagree, the header wins and this text
must be fixed.

## 1. Hardware

```
 battery (4S-6S) ─ fuse ─ reverse block ─► 5.0 V 3 A buck ─┬─► limit switch ─► servo header (5 V)
                                                           ├─► limit switch ─► LiDAR connector (5 V, optional)
                                                           │
 USB-C 5 V (bench power, flash, logs) ──────────────► OR ──┴─► 3.3 V 2 A buck ─┬─► ESP32-S3-MINI-1 + I2C mux
                                                                               └─► limit switch ─► 7 sensor ports + 1 spare
 flight controller UART1 (460800 8N1) ◄─────────────────────────────────────────► ESP32-S3
```

| Item | Choice | Why |
|---|---|---|
| MCU | ESP32-S3-MINI-1 (N8), PCB antenna | pre-certified radio, BLE 5, native USB, two cores |
| Sensor hub | TCA9548A I2C mux, one channel per sensor | sensors keep their default address; 4-wire cables; a shorted cable cannot hang the others |
| Sensors | 7 x ST VL53L7CX (8x8 zones, 60 x 60 degree view, 3.5 m) | 6 around + 1 up, about 1 g each |
| Sensor cable | JST-SH 4-pin, order GND, 3V3, SDA, SCL (Qwiic compatible) | bought breakouts plug in directly |
| Long-range sensor (optional) | LDROBOT STL-27L scanning LiDAR (LD19 / STL-19P also work): 360 degrees in one plane, 10 turns/s, one-way UART at 921600 (230400), 5 V 0.3 A, 46 g | the ring reaches 2.5 m in sunlight, which caps safe speed at about 1.5 m/s (S) and near zero (L); the LiDAR sees walls, trunks and poles 8 m and more away. It does not see overhangs, thin branches or wires |
| Servo power | 5.0 V 3 A from the flight battery, through a current-limited switch | a stalled or shorted servo cannot brown out the flight controller or this board |
| Sensor power | 3.3 V through a second current-limited switch | a shorted sensor cable cannot take the radio down |
| Input | 10–26 V (4S–6S), rated for 36 V or more | braking spikes on 6S |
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
| Console UART0 (test pads) | GPIO43 / GPIO44 | — (USB console) |

Flight-controller cable: TX, RX and GND only. The board is powered from the
battery; the flight controller's 5 V pin is not connected.

Mux channels 0–5 are the ring, clockwise seen from above, starting at the nose
(0 = front, 1 = front-right, 2 = rear-right, 3 = rear, 4 = rear-left,
5 = front-left); channel 6 looks up; channel 7 is spare. Exact position and
direction of each sensor are a per-airframe table in the firmware
(`layouts/`), taken from the CAD.

Sensor pod board: VL53L7CX, decoupling, 2.2 k pull-ups on SDA and SCL, one
JST-SH socket; about 13 x 11 mm.

## 2. Bluetooth LE

- Role: peripheral. Name `Dragon-S-xxxx` or `Dragon-L-xxxx` (last two bytes of
  the address). One central at a time.
- Security: LE Secure Connections with bonding and a six-digit passkey
  (created at first boot, shown on the USB console, written on a label). Every
  characteristic needs an encrypted, authenticated link. New phones can bond
  only while the pair button is held at power-up.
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
| SCAN | `D7A60006-…` | notify (one per LiDAR turn, 10 Hz) | header + one byte per 2-degree bin: nearest distance in 5 cm steps, clockwise from the nose (0 = nothing seen, 255 = 12.75 m or more) |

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

## 4. Obstacle messages

Every ranging cycle (10 Hz default) the firmware:

1. reads each sensor's 8x8 distances and per-zone status, drops invalid zones
   and zones in that sensor's mask (zones that see the airframe or the props);
2. turns each remaining zone into a point in the body frame (x forward, y
   right, z down) using the sensor's position and direction;
3. to the flight controller sends, for each of ArduPilot's 8 x 5 boundary faces
   that has points, the nearest point as `OBSTACLE_DISTANCE_3D` (frame
   `MAV_FRAME_BODY_FRD`, the same `time_boot_ms` for the whole cycle), and the
   nearest upward distance as `DISTANCE_SENSOR` with orientation 24 (`MAV_SENSOR_ROTATION_PITCH_90`, up);
4. to the phone sends one RANGES notification per sensor with the raw grid.

With a LiDAR fitted the firmware also checks each packet's CRC, removes noise
(intensity and consistency filter: in bright light this sensor family reports
false close returns), keeps the nearest return per 2-degree bin for each turn,
adds the nearest LiDAR return of each 45-degree sector to the
`OBSTACLE_DISTANCE_3D` set, and sends the bins to the phone as one SCAN
notification per turn. A board without LiDAR reports "not present" in STATUS
and behaves as described above.

The flight controller uses these for its own stop-or-slide avoidance
(`PRX1_TYPE = 2`); the phone uses the grids, together with its own depth
camera, for planning.

## 5. Optional Wi-Fi monitor link (off by default)

On request from the app, or by a console command, the board also opens a Wi-Fi
access point and relays MAVLink over UDP (port 14550) so a laptop running
QGroundControl can watch a test flight and send Land or Brake. The laptop uses
system id 254 so it never masks a dead phone app. It is switched off for
normal flying because Wi-Fi and Bluetooth share one radio.

## 6. Status LED

| Pattern | Meaning |
|---|---|
| slow blue blink | advertising, no phone |
| fast blue blink | pairing window open |
| green | phone connected, flight controller heard |
| yellow | phone connected, flight controller silent |
| red blink | sensor or power fault (count of blinks = sensor number, 8 = 5 V rail) |
