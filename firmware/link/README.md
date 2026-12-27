# Dragon Link firmware

The program for the small ESP32-S3 board on the drone. The board does three things:

1. It carries MAVLink messages between the iPhone (Bluetooth) and the flight controller (serial cable).
2. It reads the obstacle sensors, seven small time-of-flight sensors and optionally a scanning LiDAR, and
   turns them into obstacle messages for the flight controller and pictures for the app.
3. It watches the 5 V for the camera cradle's servo and switches the power of the sensors and the LiDAR.

The rules it follows are in [docs/dragon-link.md](../../docs/dragon-link.md), the circuit board is in
[hardware/pcb](../../hardware/pcb/README.md).

## Read this first

- **No part of this has run on a real board yet.** It is tested on a PC, against the real flight-controller
  software in its simulator, and in an emulator of the chip. Section 9 lists what only hardware can show.
- **An obstacle reading is up to 0.23 s old when it reaches the flight controller**, on Dragon-L with a LiDAR up
  to 0.25 s (typically 0.14 to 0.18 s, counted from the start of the sensor's exposure). That is above the 0.15 s
  this project aimed for, so every speed limit near obstacles has to allow for it. DESIGN.md section 6 does.
  Numbers in section 5.
- **Power: 10 to 26 V (4S to 6S), 28 V at most.** The input clamp is an SMBJ28A; a steady voltage above 28 V
  destroys it. A bare board gets its first power from a bench supply. On a 6S battery connect it only together
  with the ESC on the same leads, or with a 100 uF 50 V capacitor across its battery pads. Steps 13 to 20 of
  [the board's guide](../../hardware/pcb/README.md) lead through it.
- **The sensor positions come from the airframe's CAD, not from a built drone.** Do the hand test in section 2
  for every sensor and the one in section 7 for the LiDAR. A swapped cable or a wrong direction would make the
  drone stop for the wrong side.
- **MAVLink signing must stay off** in the flight controller: the board cannot sign its obstacle messages.

## 1. Put the firmware on the board

The board's USB-C socket is enough: USB powers the radio and the sensors, not the servo and not the LiDAR. Use
a cable that carries data. If the Mac does not see the board, hold PAIR, tap RESET, release PAIR. When you are
done, tap RESET.

### Without building anything

On GitHub open Actions, "link firmware", the newest green run, and download `dragon-link-firmware` under
Artifacts (you have to be signed in). Unpack it. Then in the Terminal, once:

```
python3 -m venv ~/esptool
~/esptool/bin/pip install esptool
```

New board (also **erases its settings, its passkey and the paired phones**):

```
~/esptool/bin/python -m esptool --chip esp32s3 write_flash 0x0 dragon-link-v1-new-board-at-0x0.bin
```

Update of a board in use (keeps all of that):

```
~/esptool/bin/python -m esptool --chip esp32s3 write_flash 0x20000 dragon-link-v1-update-at-0x20000.bin
```

For the XIAO prototype take the two files with `xiao` in the name. Newer versions of esptool call the command
`write-flash` and accept the old name with a warning. Espressif also has a page that does the same in Chrome or
Edge, <https://espressif.github.io/esptool-js/>; it was not tried for this guide.

### Build it on a Mac

The firmware is built with **ESP-IDF v5.5.7**. Once (about 2.5 GB):

```
xcode-select --install
brew install cmake ninja dfu-util python3
mkdir -p ~/esp && cd ~/esp
git clone -b v5.5.7 --depth 1 --recursive --shallow-submodules https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32s3
```

Then, in every new Terminal window:

```
. ~/esp/esp-idf/export.sh
cd <this repository>/firmware/link/esp
idf.py -p /dev/cu.usbmodem* flash monitor
```

This builds, writes the board and opens its console; leave it with Ctrl+]. `idf.py flash` keeps settings and
paired phones. For a new Dragon-L board choose the airframe with `idf.py menuconfig`, Dragon Link, or later on
the console. For the XIAO:

```
idf.py -B build-xiao -DSDKCONFIG=build-xiao/sdkconfig \
       -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.xiao" -p /dev/cu.usbmodem* flash monitor
```

No other downloads are needed: the project does not use Espressif's component registry.

### Prototype on a Seeed XIAO ESP32-S3

It runs the same firmware with bought sensor boards (VL53L7CX) behind a bought TCA9548A board. The board
cannot switch supplies or notice overloads.

| XIAO pin | Goes to |
|---|---|
| D6 (GPIO43) | flight controller UART1 RX |
| D7 (GPIO44) | flight controller UART1 TX |
| D4 (GPIO5) | TCA9548A SDA |
| D5 (GPIO6) | TCA9548A SCL |
| D3 (GPIO4) | TCA9548A RESET |
| 3V3 | TCA9548A VIN and all sensors (up to seven sensors; check the current limit of the XIAO's regulator) |
| GND | everything's GND, also the flight controller's |
| D1 (GPIO2) | LiDAR data out (optional) |
| D0 (GPIO1) | LiDAR PWM (optional) |
| 5V | LiDAR 5 V; only from a supply that delivers 0.6 A |
| TCA9548A channel 0 to 5 | sensors clockwise from the nose; channel 6 looks up |

## 2. First power-up

Do the electrical steps of the [board's guide](../../hardware/pcb/README.md) first. Then, with the console open
(`idf.py -p /dev/cu.usbmodem* monitor`, or `screen /dev/cu.usbmodem*` with your port's name, left with Ctrl+A, K, Y):

1. Type `status`. It must answer. With no sensor connected the light alternates between red blinks and slow
   blue ones; that is right.
2. `layout s` or `layout l`, then `save`.
3. `passkey` shows six digits. Write them on a label on the drone.
4. Plug in one sensor at a time and type `ranging show 0` (then 1, 2, ...). You see its picture, 8 x 8
   distances in cm, as if you were looking out of the drone.
   - Hold the board the way it will be mounted: cable socket **up**, but on Dragon-S for ports **1, 2, 4 and 5
     socket down**. The firmware knows this and turns their pictures.
   - Hold your hand to the **left** of what it sees: the left columns must change; **above**: the top rows. If
     both are the wrong way round, the board hangs the other way up than the table says: `layout turn 1 on`
     or `off`. If only left and right are swapped: `layout mirror 1 on`.
   - Port 6 looks up, its socket to the nose. A hand on the side of the nose must change the top rows, a hand on
     the drone's right side the **left** columns.
   - Point it squarely at a flat wall 1 m away: all numbers must be close to 100. If the corners read about
     120 instead, the sensor measures along slanted lines; then `dl_zone_ray()` in `core/dl_ranging.c` has to
     be changed before you rely on it.
5. With everything mounted, hang the drone up with 1 m of free space all round and type `layout learn`. It
   finds the zones that see the drone itself and ignores them from then on. `save`.
6. Connect the flight controller. `status` must say "connected, system 1". Set it up with the files in
   `ardupilot/params`.

### Pair an iPhone

1. Drone switched on, motors disarmed. **Hold the PAIR button for 2 seconds**: the light blinks blue quickly for
   two minutes. Not while switching on: held at that moment, the button starts the USB loader. If the LiDAR
   covers the buttons (Dragon-S), type `pair` on the console instead.
2. Connect in the app. The iPhone asks for the six digits.

The window closes as soon as a phone has paired, when the motors are armed, and after three wrong passkeys.
Only paired phones can connect, one at a time; up to four are remembered. Keep the window closed otherwise: that,
not the passkey, is the real lock, because somebody who records a complete pairing nearby can compute a passkey
that never changes. To start over type `bonds clear` and also remove the drone on the iPhone (Settings,
Bluetooth, Forget This Device).

### Arming

The flight controller refuses to arm ("PRX1: No Data") until every fitted sensor works, about 16 s after
power-up, and while anything is nearer than 0.6 m. Take off from a flat pad: grass or a slope beside the drone
can count as an obstacle. After landing it may show a proximity complaint for 2 to 3 s; that is harmless.

## 3. What the light says

| Light | Meaning |
|---|---|
| slow blue blink | waiting for a phone |
| fast blue blink | a new phone may pair |
| green | phone connected, flight controller heard |
| yellow | phone connected, flight controller silent |
| red blinks, pause | fault. 1 to 7: sensor on port 0 to 6. 8: the servo's 5 V is overloaded. 9: the sensors' 3.3 V is overloaded. 10: sensor on port 7. 11: the LiDAR is silent |

11 is normal on USB power with a LiDAR configured: USB does not feed it. The XIAO's single light only blinks.

## 4. Console commands

| Command | What it does |
|---|---|
| `status` | everything at a glance |
| `ranging` | obstacle sensors: settings and state |
| `ranging on`, `off` | all of them |
| `ranging rate <1..15>` | measurements per second. Leave it at 10 |
| `ranging limits <min> <max>` | ignore everything nearer or farther, mm |
| `ranging restart [<0..7>]` | start all sensors, or one, from scratch |
| `ranging show <0..7>` | picture of one sensor, cm |
| `layout` | where the sensors sit and look |
| `layout s`, `layout l` | load the built-in table for a drone |
| `layout set <0..7> <x> <y> <z> <yaw> [<pitch> [<roll>]]` | one sensor: mm forward, right, down; degrees |
| `layout use <0..7> off`, `ring`, `up` | not fitted, looks around, looks up |
| `layout turn <0..7> on`, `off` | its board hangs upside down, cable socket down |
| `layout mirror <0..7> on`, `off` | swap left and right of its picture |
| `layout mask <0..7> <16 hex digits>`, `none` | ignore zones: two digits per row from the top, lowest bit = left column |
| `layout learn [<seconds>]`, `stop` | find the zones that see the drone itself |
| `lidar` | LiDAR: settings, state, and where it sees the nearest thing |
| `lidar off`, `auto`, `stl27l`, `ld19` | which one is connected |
| `lidar at <x> <y> <z> <yaw>` | its place |
| `lidar inverted on`, `off` | mounted upside down |
| `lidar limits <min> <max>` | mm, 0 = built-in value |
| `lidar filter <bright> <dark> <points> <turns>` | noise filter, 0 = built-in value, see section 7 |
| `wifi on`, `off` | link for a laptop, off after every power-up |
| `save` | keep the current settings over a restart |
| `passkey` | the six digits for pairing |
| `pair` | open the pairing window |
| `bonds`, `bonds clear` | paired phones; forget them all |
| `memory`, `restart`, `help` | |

Settings work at once and are lost at the next start unless you type `save`. The app can change the same
settings over Bluetooth. Whatever writes to flash or restarts the board waits or is refused while the motors are
armed.

## 5. How it works, and the numbers

```
iPhone <--Bluetooth--> [cut into whole MAVLink frames] <--> queue <--> serial port 460800 <--> flight controller
   ^                                                                          ^
   |  pictures at once                                                        |  a set of obstacle messages every 30 ms
   +------------------- sensor reader <--I2C 400 kHz--> 7 sensors ------------+
   +------------------- LiDAR reader  <--serial port--- LiDAR ----------------+
```

Everything that decides something is in `core/`, plain C without any hardware, so it runs on a PC in tests. `esp/`
connects it to the chip. Core 0 of the processor belongs to Bluetooth. On core 1, most urgent first: read from
the flight controller, write to it, the 10 ms housekeeping round, Bluetooth output, LiDAR input, sensor reader,
Wi-Fi, sensor starter, console and flash. No memory is requested after start-up in the data path, no queue
grows, and nothing waits for the phone. A task that hangs for 2 s restarts the board, and the start is written
into the flight controller's log with its reason.

**The heartbeat rule.** The flight controller's failsafe for a lost phone listens for heartbeats with system
id 255. The board's own messages carry the flight controller's id and component 196, and the function that
builds frames refuses 255. So a dead phone, a dead app and a dead board all look the same to the flight
controller, and it brings the drone home after 3 s.

**Way of a command or a telemetry message** (estimates): the next Bluetooth slot comes every 15 ms, the board
needs 1 to 2 ms, a 50 byte frame 1 ms on the wire. About 10 ms in the middle, 20 ms at worst, plus one slot for
every repetition the radio needs.

### Sensor bus budget

One I2C bus at 400 kHz, the multiplexer's limit, serves seven sensors with 8 x 8 zones.

| Per frame and sensor | Bytes | Time at 400 kHz |
|---|---|---|
| choose the sensor's channel | 2 | 0.05 ms |
| ask whether a frame is ready, 1 to 3 times | 8 each | 0.18 ms each |
| read the frame | 320 + 4 address | 7.3 ms |

At the planned **10 frames per second from each sensor** that is about 55 % of the bus on paper, and **63 % in the
simulation** below, which adds the driver's own time and reckons with 375 kHz. There is no automatic step down
to a lower rate: if the bus were twice as slow as assumed, all sensors would drop alike to 8.3 frames per
second. `ranging rate 5` halves the load by hand.

### Age of an obstacle reading

From the start of the sensor's 100 ms exposure to the last byte at the flight controller, simulated with the
firmware's real scheduling code (`tests/test_latency.c`; 8 runs of 300 s per line, sensor clocks up to 2 %
apart, 100 us driver time per transfer):

| Case | half of all | 99 % | worst | bus | serial line |
|---|---|---|---|---|---|
| 10 Hz, wall ahead | 139 ms | 164 ms | 197 ms | 63 % | 31 % |
| 10 Hz, obstacles all round | 162 ms | 194 ms | **225 ms** | 63 % | 45 % |
| 10 Hz, the same on Dragon-L with a LiDAR | 179 ms | 221 ms | **248 ms** | 63 % | 42 % |
| 10 Hz, one sensor being restarted in flight | 139 ms | 165 ms | 189 ms | 97 % | 31 % |
| 10 Hz, sensors run 8 % fast | 131 ms | 159 ms | 185 ms | 65 % | 31 % |
| 10 Hz, sensors run 8 % slow | 146 ms | 172 ms | 202 ms | 62 % | 31 % |
| 10 Hz, bus 1.5 times slower than assumed | 148 ms | 192 ms | 221 ms | 94 % | 31 % |
| 10 Hz, bus 2 times slower (8.3 frames/s) | 192 ms | 250 ms | 259 ms | 100 % | 31 % |
| 15 Hz, wall ahead | 108 ms | 139 ms | 163 ms | 94 % | 31 % |
| 5 Hz, wall ahead | 238 ms | 258 ms | 281 ms | 33 % | 31 % |

Of the worst case at 10 Hz, 100 ms are exposure, up to 59 ms go by until the frame is found, read and has waited
for its turn on the bus, up to 30 ms (50 ms with obstacles all round, 70 ms with a LiDAR as well) until the next
set of messages, and 11 ms (22 and 31 ms) on the serial line. **All of this comes on top of the flight
controller's own reaction**, 0.25 s (Dragon-S) and 0.65 s (Dragon-L) from the arrival of the message to braking.
15 Hz would save 30 ms but leaves no room on the bus if it is slower than assumed, so the rate stays at 10.

LiDAR readings are younger: what lies ahead is about 50 ms old at the end of a turn, other directions up to
100 ms, plus the wait for the next set. Dim, small things need two turns.

### Start-up, and a sensor that fails

Each sensor needs its own program after every power-up: 92,537 bytes, at least 2.1 s on the bus plus 0.4 s of
waiting. They are started one after another; **all seven deliver after 16.3 s** (simulated).

What the app sees meanwhile, in STATUS:

- `sensors_ok` gains one bit after another until it equals `sensors_fitted`; grids arrive from the sensors that
  are ready.
- `DL_FLAG_PRX_HELD` is set: obstacle messages are held back, so the flight controller refuses to arm.
- `fault_code` stays 0 for the first 30 s. A sensor that is still missing then shows as fault 1 to 7.

**In flight** a sensor that stops delivering is noticed after 0.4 to 0.5 s: its bit in `sensors_ok` goes out and
its fault code appears. The other six keep their full rate while it is started again in the gaps (5.4 s); after
plugging a cable back in it took 10.9 s until it delivered. Obstacle messages go on with the sensors that work.
The flight controller does not notice a blind side, so the app has to. A sensor that stays stuck needs its supply
switched off and on. That stops all seven for a moment, so the board does it only while the motors are disarmed,
twice at most.

If all obstacle messages stop in flight the flight controller **does nothing**: no text, no failsafe, and its
stop function forgets the last obstacles after 1 to 2 s. The app must treat ring data older than 0.5 s as blind.

### Bluetooth budget

| Content | kB/s |
|---|---|
| sensor pictures, 7 x 136 bytes, 10 per second | 9.5 |
| MAVLink telemetry (estimate) | 2.5 |
| LiDAR pictures, 192 bytes, 10 per second | 1.9 |
| STATUS, 80 bytes, 2 per second | 0.2 |
| **all** | **about 14** |

Others report 25 to 75 kB/s from an iPhone at the 15 ms interval that this board asks for; it has not been
measured here. If it does not fit, sensor pictures are left out first, then LiDAR pictures (always the older
one), then telemetry that has been replaced by a newer message. Acknowledgements, parameters, texts and
missions are lost only if the whole buffer is full. STATUS counts every loss.

## 6. Where the sensors sit, and how to change that

| Port | Looks | Dragon-S, mm forward, right, down | Dragon-L |
|---|---|---|---|
| 0 | to the nose | 77, 0, -3 | 137, 0, -10 |
| 1 | front right, 60 degrees | 82, 103, -16, **socket down** | 118, 126, 23 |
| 2 | rear right, 120 degrees | -82, 103, -16, **socket down** | -118, 126, 23 |
| 3 | to the tail, 180 degrees | -134, 0, -33 | -161, 0, -39 |
| 4 | rear left, 240 degrees | -82, -103, -16, **socket down** | -118, -126, 23 |
| 5 | front left, 300 degrees | 82, -103, -16, **socket down** | 118, -126, 23 |
| 6 | up, socket to the nose | -129, -20, -66 | -156, -21, -87 |
| 7 | not used | | |
| LiDAR | all round | 30, 4, -88, plug to the right | 15, 0, -110, plug to the nose |

Where nothing else is said the cable socket is up. The numbers come from [the CAD](../../hardware/cad/README.md),
section 2(d). They run from the middle between the four motors, at the height of the main plate's upper face, to
the middle of the sensor's face; for the LiDAR to its beam, which is 27 mm above its base. Negative means to the
rear, to the left or above.

- **To change them on one drone, without building:** for example `layout set 1 82 103 -16 60`, `layout turn 1 on`,
  then `save`. `layout` shows the result.
- **For all drones:** change the table in `layouts/dragon_s.h` or `layouts/dragon_l.h` and its copy in
  `tests/test_airframes.c`, build and flash. A board with stored settings keeps its old numbers until you type
  `layout s` or `layout l`, repeat `layout learn`, and `save`.

A centimetre more or less does not matter; a wrong direction or a swapped port does. Do the hand test of
section 2 again after every change.

What the sensors miss, and one thing they invent:

- **They miss a strip between two neighbours.** It is equally wide at every distance, so a pole or a trunk thinner
  than the strip stays invisible even while the drone flies straight at it, for example exactly sideways. Turning
  by about 5 degrees uncovers it. Calculated from the table and a view of 60 degrees; in the simulator a post of
  10 cm, 2 m away, was missed at 270 and 330 degrees. The LiDAR has no such gap at its own height.

  | Direction | Dragon-S | Dragon-L |
  |---|---|---|
  | 30 and 330 degrees, beside the nose | 87 mm | 119 mm |
  | 90 and 270 degrees, to the right and left | **165 mm** | **235 mm** |
  | 150 and 210 degrees, beside the tail | 115 mm | 131 mm |

- **They miss what is obliquely above or below.** The ring's pictures end 30 degrees above and below the horizon,
  the top sensor's 30 degrees beside the vertical. A branch in between is invisible, also to the LiDAR.
- **They invent a ceiling beside a wall.** A tall wall beside the drone reaches into the top sensor's view and is
  reported as a ceiling at about twice the distance of the wall (2.2 m at 1.1 m from it in the simulator). The
  flight controller may then refuse to climb close to a wall.

## 7. LiDAR and servo

**Supported:** LDROBOT STL-27L (921600 baud), LD19 and STL-19P (230400 baud). Type `lidar stl27l` or
`lidar ld19`, then `save`. Do the cable test in section 4 of the board's guide first.

**Direction.** The LiDAR counts its angles clockwise from the small triangle on its cap, and seen from above its
plug is a quarter turn clockwise from that triangle (maker's drawings). With the plug to the nose, as on Dragon-L,
the triangle points to the left; with the plug to the right, as on Dragon-S, it points to the nose. The built-in
tables say so. Check it once:

1. Propellers off, battery or bench supply connected, `lidar stl27l`. After 5 seconds `lidar` must show about 10
   turns per second.
2. Stand in front of the drone and hold a hand half a metre from its middle, in front of the nose and level with
   the LiDAR's dark window. Nothing else may be nearer. Type `lidar`: the last line must read about
   `nearest 0.50 m at 0 deg`. Up to 10 degrees more or less are fine (350 is 10 less).
3. The same to the right of the drone must show about 90 degrees.
4. If step 2 shows another angle, subtract it from the yaw that `lidar` prints and set the result. Example for
   Dragon-L: the yaw is -90 and your hand shows at 90, so type `lidar at 15 0 -110 -180`. If step 3 shows 270, the
   LiDAR is upside down: type `lidar inverted on` and start again at step 2. In the end `save`.

**Power.** The LiDAR gets its 5 V 2 s after the board has started, so that it does not start together with the
servo's first move. It has 5 s to send good data; later 2 s of silence count as failure. Then it is switched off
for 5 s and tried again, at most three times, and never while the servo's supply is overloaded. After that it
stays off with fault 11 until you type a `lidar` command that sets its type, or restart the board.

**Noise filter.** In bright light these LiDARs report things that are not there, and a ring of false obstacles
would stop the drone in mid-air. So the firmware looks at groups of neighbouring points: large or bright groups
count at once, too small or dark and near ones never, and the rest only if something was there in one of the two
turns before. Built-in values: `lidar filter 30 10 3 2` for the STL-27L, `220 15 2 2` for the LD19.
`lidar filter 1 0 0 0` switches it off.

| Simulated false returns, random places | 2-degree directions with a false obstacle per turn, unfiltered | filtered |
|---|---|---|
| LD19, 5 % of all points, 0.2 to 12 m | 21.7 | 0.0003 |
| LD19, 20 %, 0.2 to 12 m | 76.5 | 0.04 (2.5 % of the turns have one) |
| LD19, 50 %, 0.2 to 2 m | 146.7 | 0.01 |
| STL-27L, 20 %, 0.2 to 25 m | 167.6 | 0.002 |

| Share of turns in which a real, dim thing is reported | LD19 | with 20 % false returns | STL-27L | with 20 % false returns |
|---|---|---|---|---|
| wall, 8 m | 100 % | 100 % | 100 % | 100 % |
| trunk 30 cm thick, 10 m | 100 % | 66 % | 100 % | 98 % |
| trunk 10 cm, 6 m | **0 %** | 1 % | 100 % | 97 % |
| post 5 cm, 4 m | **0 %** | 0 % | 100 % | 94 % |
| post 5 cm, 1 m | 94 % | 91 % | 100 % | 100 % |

The LD19 has a quarter of the points, so thin things are found late or not at all: prefer the STL-27L. Neither
sees anything above or below its plane, nor wires and thin branches.

Sources: LDROBOT's own software `ldlidar_stl_sdk` (commit 09d1003, MIT), the development manuals of the LD06
(v1.0), LD19 (v2.5) and STL-27L (DFRobot SEN0589, V0.3), and the data sheets of LD19 (V1.0) and STL-27L. **Not
stated there or marked "TBD", so assumed:** how bright real returns and false returns are (the two brightness
limits), how noise looks in sunlight, the STL-27L's current (290 mA running, 540 mA starting) and its mass. The
filter was also run over published recordings of an LD06: 8,441 packets with 2 errors, 26 of 452 points per turn
dropped (the maker's own filter drops 33).

**Servo.** The board cannot stop the cradle's servo, it can only report trouble: when the servo's 5 V switch
limits the current (at about 2.2 A), STATUS is sent at once with `DL_FLAG_SERVO_FAULT` and fault 8, both stay for
2 s after the end, and `servo_faults` counts every event, however short. The app must then move the cradle back.

## 8. Laptop over Wi-Fi

`wifi on`, or the same order from the app, opens a network with the drone's name; `status` shows its password.
Start QGroundControl on the laptop, it listens on UDP port 14550 by itself. **Set its MAVLink system id to 254**
in its settings: with its default, 255, it would hide a dead phone from the flight controller, so the board
drops everything it sends and `status` says so.

The laptop can watch, read parameters, and switch to Land or Brake. Everything else it sends is dropped and
counted, also arming and disarming; at most 64 messages per second pass. Wi-Fi shares the radio with
Bluetooth: use it for test flights only. It is off after every power-up.

## 9. What was tested, and what only hardware can show

Everything below was run on a PC (Ubuntu 24.04) with this version of the code.

| What | How | Result |
|---|---|---|
| The portable core and ST's sensor driver | `ctest`: 16 programs with 22.3 million single checks | passed, also with clang, and with the compiler's detectors for memory errors, undefined behaviour and missing locks |
| Own MAVLink frames | compared with pymavlink byte by byte | identical |
| Message table | compared with ArduPilot's definitions | up to date |
| Damaged data | 20,000 sensor frames per kind of damage, cable pulled at each of the 492 steps of a sensor start, garbage and cut frames on every input | refused or limited to the damaged zones; never a wrong length, never a crash |
| Flight | the real ArduCopter 4.7.3 in its simulator, 64 checks | passed, see below |
| Firmware for the board | ESP-IDF v5.5.7, no warnings | 1,208,368 bytes, 38 % of its 3 MB slot; 61 % of the main memory in use before start-up |
| Firmware for the XIAO | the same | 1,206,528 bytes |
| Start-up, console, settings in flash, serial port | the firmware without its radio in Espressif's emulator (QEMU), 16 checks | passed |
| The build on GitHub | `.github/workflows/link-firmware.yml` | its steps were tried here one by one, but not the workflow itself and not Espressif's container |

Flights in the simulator, closest distance between an obstacle and the drone's centre (all numbers, conditions
and commands: [tests/sitl/RESULTS.md](tests/sitl/RESULTS.md)):

| Straight at a wall, the phone never brakes | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s | 6 m/s | 8 m/s |
|---|---|---|---|---|---|---|---|
| Dragon-S, ring | 1.07 | 1.02 | 0.92 | **hit** | | | |
| the same, the ring sees only 2.5 m (sun) | 1.11 | 1.04 | 0.30 | **hit** | | | |
| Dragon-S with a LiDAR, wall seen from 10 m | 1.08 | 1.09 | 1.07 | 1.18 | | | |
| Dragon-L, ring | 2.16 | 2.04 | 1.25 | **hit** | | | |
| the same, the ring sees only 2.5 m (sun) | 2.03 | 1.34 | 0.37 | **hit** | | | |
| Dragon-L with a LiDAR, wall seen from 10 m | | 2.22 | 2.20 | 2.22 | 2.23 | 2.18 | **hit** |

Metres, the worst of 2 to 7 runs. The margin set is 1 m (S) and 2 m (L), the body ends 0.15 m and 0.28 m from the
centre. This is the last line of defence; the app flies slower than that (DESIGN.md section 6).

- **Lost phone:** the flight controller turned back 3.1 to 3.4 s after the phone's last heartbeat while the board
  went on sending its own heartbeats and obstacle messages. With the heartbeat rule broken on purpose it never
  noticed.
- **Arming** is refused with a dead sensor, without obstacle messages, or with something 0.45 m in front.
- **Obstacle messages stop in flight:** no reaction. A drone held in front of a wall moved on after 2.0 s.
- **A position target behind a tree** is flown straight into the tree, because the stop function works for velocity
  orders only. ArduPilot's path planner, off in our settings, gets round it if the target is sent once and not
  repeated. Its margin has to stay at the default 5 m: with 1 m it flew through a wide wall.

**Only real hardware can show:**

- the board itself: supplies, pins, the USB connection, the emulator does not have them;
- Bluetooth: whether the iPhone accepts the 15 ms interval and long packets, how much really gets through, the
  range, and what motors, ESC and Wi-Fi do to it;
- pairing with a real iPhone;
- the sensors: range in sunlight (2 to 2.5 m is expected instead of 3.5 m), on dark or wet surfaces, crosstalk
  between neighbours, the order and orientation of the zones, whether distances are measured straight ahead or
  along the slanted ray, rain, dust, and how much the propellers disturb them;
- the bus: the real clock with these cables, ST's program upload, unplugging in flight;
- the LiDAR: real brightness, false returns in the sun, vibration;
- the age of the readings: only the scheduling is real in the model;
- the processor's load with everything running. Look at `memory` after a long run.

## 10. Run the tests

```
python3 -m venv ~/venvs/link && . ~/venvs/link/bin/activate && pip install pymavlink numpy pyyaml
cmake -S firmware/link -B ~/build-link/host && cmake --build ~/build-link/host -j
ctest --test-dir ~/build-link/host --output-on-failure
```

Add `-DDL_SANITIZE=address,undefined` or `-DDL_SANITIZE=thread` for the detectors. The flights are described in
`tests/sitl/RESULTS.md`, the emulator run at the top of `tests/emulator/run.py`.

| Folder | Content |
|---|---|
| `include/` | the protocol between board and app, also compiled by the app |
| `core/` | everything that decides something |
| `layouts/` | where the sensors sit |
| `esp/` | the program for the chip; `esp/main/board.h` has the pins |
| `python/` | use the core from Python, for test rigs |
| `tests/`, `tools/` | tests; scripts that generated the message table and test data |

## 11. Licences of other people's work

| What | Where | Licence |
|---|---|---|
| ST's VL53L7CX Ultra Lite Driver 2.0.0, unmodified | `esp/components/vl53l7cx/st/`, from <https://github.com/STMicroelectronics/x-cube-tof1>, commit c12709c3ac802d91dd2a215178f53cb94c024709 | BSD 3-Clause, Copyright 2022 STMicroelectronics. Text: `LICENSE.md` beside the code. It allows passing on source and binary, for any hardware; the notice must go with both, so the download from GitHub contains it |
| ESP-IDF with FreeRTOS, NimBLE and its other parts | not in this repository, but in the built firmware | Apache 2.0 and others, listed in ESP-IDF's documentation under "Copyrights and Licenses" |

`core/dl_msg_table.c` was generated from MAVLink's message definitions with `tools/gen_msg_table.py`. The LiDAR's data
format was taken from LDROBOT's manuals and software; none of its code is used.
