# Dragon Link firmware

The program for the small ESP32-S3 board on the drone. The board does three things:

1. It carries MAVLink messages between the iPhone (Bluetooth) and the flight controller (serial cable).
2. It reads the obstacle sensors, a scanning LiDAR ("the scanner", standard on both drones) and, if you fit it, a
   ring of seven small time-of-flight sensors, and turns them into obstacle messages for the flight controller and
   pictures for the app.
3. It watches the 5 V for the camera cradle's servo and switches the power of the sensors and the LiDAR.

The rules it follows are in [docs/dragon-link.md](../../docs/dragon-link.md), the circuit board is in
[hardware/pcb](../../hardware/pcb/README.md).

## Read this first

- **No part of this has run on a real board yet.** It is tested on a PC, against the real flight-controller
  software in its simulator, and in an emulator of the chip. Section 9 lists what only hardware can show.
- **The ring is an option, and by day it is nearly blind.** Its sensors reach 0.25 to 0.5 m on a dull day and 0.75
  to 2 m in the dark, says their maker. Reckon with **0.3 m by day and 0.8 m in dim light** until you have measured
  your own (section 6).
- **No ring fitted? Type `ring off`, then `save`.** A new board expects ring and scanner, and holds everything back
  while one of them is missing.
- **An obstacle reading of the scanner is up to 0.14 s old when it reaches the flight controller**, straight ahead
  0.09 s. Readings of the ring are up to 0.23 s old, with a scanner beside it up to 0.26 s (typically 0.14 to 0.18 s,
  counted from the start of the exposure). That is above the 0.15 s this project aimed for, so every speed limit
  near obstacles has to allow for it. DESIGN.md section 6 does. Numbers in section 5.
- **Power: 10 to 26 V (4S to 6S), 28 V at most.** The input clamp is an SMBJ28A; a steady voltage above 28 V
  destroys it. A bare board gets its first power from a bench supply. On a 6S battery connect it only together
  with the ESC on the same leads, or with a 100 uF 50 V capacitor across its battery pads. Steps 13 to 20 of
  [the board's guide](../../hardware/pcb/README.md) lead through it.
- **The sensor positions come from the airframe's CAD, not from a built drone**, and that is not final yet. Do the
  hand test in section 2 for every sensor and the one in section 7 for the LiDAR. A swapped cable or a wrong
  direction would make the drone stop for the wrong side.
- **MAVLink signing must stay off** in the flight controller: the board cannot sign its obstacle messages.

## 1. Put the firmware on the board

The board's USB-C socket is enough: USB powers the radio and the sensors, not the servo and not the LiDAR. Use
a cable that carries data. If the Mac does not see the board, hold PAIR, tap RESET, release PAIR. When you are
done, tap RESET. With the scanner above the board the buttons are hard to reach (on Dragon-S only with the end of a
pen), so load the first firmware before you fit it; updates need no button.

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
| D1 (GPIO2) | LiDAR data out |
| D0 (GPIO1) | LiDAR PWM (optional) |
| 5V | LiDAR 5 V; only from a supply that delivers 0.6 A |
| TCA9548A channel 0 to 5 | sensors clockwise from the nose; channel 6 looks up |

## 2. First power-up

Do the electrical steps of the [board's guide](../../hardware/pcb/README.md) first. Then, with the console open
(`idf.py -p /dev/cu.usbmodem* monitor`, or `screen /dev/cu.usbmodem*` with your port's name, left with Ctrl+A, K, Y):

1. Type `status`. It must answer. As long as the scanner or a sensor of the ring is missing, the light blinks red
   between slow blue blinks; that is right.
2. `layout s` or `layout l`. This loads the places of all sensors and expects the scanner. **Without a ring also
   `ring off`.** Then `save`.
3. `passkey` shows six digits. Write them on a label on the drone.
4. Only with a ring: plug in one sensor at a time and type `ranging show 0` (then 1, 2, ...). You see its picture,
   8 x 8 distances in cm, as if you were looking out of the drone.
   - **Ports 0 and 3** (nose and tail): hold the board as it will be mounted, cable socket up. Your hand **above**
     what it sees must change the top rows, to the **left** the left columns. If both are the wrong way round, the
     board hangs upside down: `layout turn 0 on`. If only left and right are swapped: `layout mirror 0 on`.
   - **Ports 1, 2, 4 and 5** (the corners): these boards stand on a corner, turned by 45 degrees clockwise as you
     look out from the drone. The socket then points up and to the right on Dragon-L, down and to the left on
     Dragon-S. So their pictures stand on a corner too: your hand **above** must change the **top left corner** of
     the picture, to the **right** the top right one, **below** the bottom right one, to the **left** the bottom left
     one. If the hand above changes the **top right** corner, the board is turned the other way:
     `layout roll 1 -45`. If it changes the **bottom right** corner, the board hangs the other way up than the table
     says: `layout turn 1 on` or `off`. If the **bottom left** one, both.
   - **Port 6** looks up, its socket to the nose. A hand on the side of the nose must change the top rows, a hand on
     the drone's right side the **left** columns.
   - Point each one squarely at a white wall 30 cm away: all numbers must be close to 30. If the corners read about
     36 instead, the sensor measures along slanted lines; then `dl_zone_ray()` in `core/dl_ranging.c` has to be
     changed before you rely on it.
5. Only with a ring: with everything mounted, hang the drone up with 1 m of free space all round and type
   `layout learn`. It finds the zones that see the drone itself and ignores them from then on. Do it again with a
   propeller blade pointing at each corner sensor. `save`.
6. Connect the flight controller. `status` must say "connected, system 1". Set it up with the files in
   `ardupilot/params`.

### Pair an iPhone

1. Drone switched on, motors disarmed. **Hold the PAIR button for 2 seconds**: the light blinks blue quickly for
   two minutes. Not while switching on: held at that moment, the button starts the USB loader. If the button is
   hard to reach on the finished drone, type `pair` on the console instead.
2. Connect in the app. The iPhone asks for the six digits.

The window closes as soon as a phone has paired, when the motors are armed, and after three wrong passkeys.
Only paired phones can connect, one at a time; up to four are remembered. Keep the window closed otherwise: that,
not the passkey, is the real lock, because somebody who records a complete pairing nearby can compute a passkey
that never changes. To start over type `bonds clear` and also remove the drone on the iPhone (Settings,
Bluetooth, Forget This Device).

### Arming

The flight controller refuses to arm ("PRX1: No Data") until everything that is fitted works: the scanner about 6 s
after power-up, a ring about 16 s. It also refuses while anything is nearer than 0.6 m. Take off from a flat pad:
grass or a slope beside the drone can count as an obstacle. After landing it may show a proximity complaint for 2 to
3 s; that is harmless.

## 3. What the light says

| Light | Meaning |
|---|---|
| slow blue blink | waiting for a phone |
| fast blue blink | a new phone may pair |
| green | phone connected, flight controller heard |
| yellow | phone connected, flight controller silent |
| red blinks, pause | fault. 1 to 7: sensor on port 0 to 6. 8: the servo's 5 V is overloaded. 9: the sensors' 3.3 V is overloaded. 10: sensor on port 7. 11: the LiDAR is silent |

11 is normal on USB power, which does not feed the scanner. 1 to 7 on a drone without a ring: `ring off`, `save`.
Fault 1 to 7 and 10 appear 30 s after the start at the earliest. The XIAO's single light only blinks.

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
| `ring`, `ring on`, `off` | is the ring of small sensors fitted? With `off` nothing waits for them, and nothing reports them missing |
| `layout` | where the sensors sit and look |
| `layout s`, `layout l` | load the built-in table for a drone, with its scanner; forgets the ignored zones |
| `layout set <0..7> <x> <y> <z> <yaw> [<pitch> [<roll>]]` | one sensor: mm forward, right, down; degrees |
| `layout use <0..7> off`, `ring`, `up` | not fitted, looks around, looks up |
| `layout roll <0..7> <degrees>` | its board is turned about its line of sight, clockwise looking out; minus: the other way |
| `layout turn <0..7> on`, `off` | its board hangs upside down, cable socket down |
| `layout mirror <0..7> on`, `off` | swap left and right of its picture |
| `layout mask <0..7> <16 hex digits>`, `none` | ignore zones: two digits per row of the picture from the top, lowest bit = left column |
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
   +------------------- LiDAR reader  <--serial port--- LiDAR ----------------+
   +------------------- sensor reader <--I2C 400 kHz--> ring (option) --------+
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

Only with a ring. One I2C bus at 400 kHz, the multiplexer's limit, serves seven sensors with 8 x 8 zones.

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

From the moment the scanner's beam meets the obstacle, or from the start of a ring sensor's 100 ms exposure, to the
last byte at the flight controller. Simulated with the firmware's real scheduling code (`tests/test_latency.c`; 8
runs of 300 s per line, the clocks of sensors and scanner up to 2 % apart, 100 us driver time per transfer):

| Case | half of all | 99 % | worst | bus | serial line |
|---|---|---|---|---|---|
| **Scanner alone, straight ahead** | 74 ms | 89 ms | **90 ms** | 0 % | 26 % |
| Scanner alone, the oldest of all its directions | 125 ms | 139 ms | **141 ms** | 0 % | 26 % |
| **Ring**, 10 Hz, wall ahead | 139 ms | 164 ms | 197 ms | 63 % | 31 % |
| obstacles all round | 162 ms | 194 ms | **225 ms** | 63 % | 45 % |
| the same on Dragon-L with a scanner as well | 179 ms | 220 ms | **255 ms** | 63 % | 42 % |
| one sensor being restarted in flight | 139 ms | 165 ms | 189 ms | 97 % | 31 % |
| sensors run 8 % fast | 131 ms | 159 ms | 185 ms | 65 % | 31 % |
| sensors run 8 % slow | 146 ms | 172 ms | 202 ms | 62 % | 31 % |
| bus 1.5 times slower than assumed | 148 ms | 192 ms | 221 ms | 94 % | 31 % |
| bus 2 times slower (8.3 frames/s) | 192 ms | 250 ms | 259 ms | 100 % | 31 % |
| 15 Hz, wall ahead | 108 ms | 139 ms | 163 ms | 94 % | 31 % |
| 5 Hz, wall ahead | 238 ms | 258 ms | 281 ms | 33 % | 31 % |

**All of this comes on top of the flight controller's own reaction**, 0.25 s (Dragon-S) and 0.65 s (Dragon-L) from
the arrival of the message to braking.

- **Scanner:** a turn takes 100 ms and ends behind the drone, so what lies ahead is 50 ms old when the turn is
  complete, and what lies just to the left of the tail 100 ms. Then come up to 20 ms until the next set of messages and
  10 ms on the serial line. Dim, small things have to be seen in two turns, which adds 100 ms.
- **Ring:** of the worst case at 10 Hz, 100 ms are exposure, up to 59 ms go by until the frame is found, read and has
  waited for its turn on the bus, up to 30 ms (50 ms with obstacles all round, 70 ms with a scanner as well) until the
  next set, and 11 ms (22 and 31 ms) on the serial line. 15 Hz would save 30 ms but leaves no room on the bus if it is
  slower than assumed, so the rate stays at 10.

### Start-up, and a sensor that fails

**The scanner** gets its power 2 s after the board has started. With the 3 s that its maker allows for reaching its
speed, the first obstacle message leaves after 5.2 s (STL-27L) or 5.7 s (LD19; both simulated).

**The ring:** each sensor needs its own program after every power-up: 92,537 bytes, at least 2.1 s on the bus plus
0.4 s of waiting. They are started one after another; **all seven deliver after 16.3 s** (simulated).

What the app sees meanwhile, in STATUS:

- `sensors_fitted` is 0 when no ring is fitted. Otherwise `sensors_ok` gains one bit after another until it equals
  `sensors_fitted`; grids arrive from the sensors that are ready.
- `DL_FLAG_PRX_HELD` is set: obstacle messages are held back, so the flight controller refuses to arm.
- `fault_code` stays 0 for the first 30 s. A sensor that is still missing then shows as fault 1 to 7. A silent
  scanner shows as fault 11 after three more tries, about 40 s after the start.

**If the scanner fails in flight** and there is no ring, the board has nothing left to report and the obstacle
messages stop. It switches the scanner off for 5 s and on again, three times at most; in the simulator the drone saw
again 0.4 s after the scanner had come back to life.

**A sensor of the ring** that stops delivering in flight is noticed after 0.4 to 0.5 s: its bit in `sensors_ok` goes
out and its fault code appears. The other six keep their full rate while it is started again in the gaps (5.4 s); after
plugging a cable back in it took 10.9 s until it delivered. Obstacle messages go on with the sensors that work.
The flight controller does not notice a blind side, so the app has to. A sensor that stays stuck needs its supply
switched off and on. That stops all seven for a moment, so the board does it only while the motors are disarmed,
twice at most.

If all obstacle messages stop in flight the flight controller **does nothing**: no text, no failsafe, and its
stop function forgets the last obstacles after 1 to 2 s. So the app has to watch the age of what it gets from scanner
and ring itself, and treat anything older than 0.5 s as blind.

### Bluetooth budget

| Content | kB/s |
|---|---|
| MAVLink telemetry (estimate) | 2.5 |
| LiDAR pictures, 192 bytes, 10 per second | 1.9 |
| STATUS, 80 bytes, 2 per second | 0.2 |
| **all without a ring** | **about 5** |
| pictures of the ring, 7 x 136 bytes, 10 per second | 9.5 |
| **all with a ring** | **about 14** |

Others report 25 to 75 kB/s from an iPhone at the 15 ms interval that this board asks for; it has not been
measured here. If it does not fit, sensor pictures are left out first, then LiDAR pictures (always the older
one), then telemetry that has been replaced by a newer message. Acknowledgements, parameters, texts and
missions are lost only if the whole buffer is full. STATUS counts every loss.

## 6. Where the sensors sit, and what the ring can see

| Port | Looks | Its board |
|---|---|---|
| 0 | to the nose | upright |
| 1 | front right, 60 degrees | **on a corner** |
| 2 | rear right, 120 degrees | **on a corner** |
| 3 | to the tail, 180 degrees | upright |
| 4 | rear left, 240 degrees | **on a corner** |
| 5 | front left, 300 degrees | **on a corner** |
| 6 | up | socket to the nose |
| 7 | not used | |
| scanner | all round | plug to the right on Dragon-S, to the nose on Dragon-L |

The upright boards have their cable socket up. The four corner boards are turned by 45 degrees clockwise, as you
look out from the drone. On Dragon-L that starts from "socket up", so the socket points up and to the right. On
Dragon-S it starts from "socket down", because a cable leaving upward would cross the propeller's inlet, so the
socket points down and to the left.

Where they sit, in millimetres, is written in one place for each drone, `layouts/dragon_s.h` and
`layouts/dragon_l.h`, and `layout` prints what the board uses. The numbers come from
[the CAD](../../hardware/cad/README.md), section 2(d). They run from the middle between the four motors, at the
height of the main plate's upper face, to the middle of the sensor's face; for the scanner to its beam, which is
27 mm above its base. x is forward, y to the right, z down.

**Both tables are those of the frames as they are drawn now.** On both drones the axis that the scanner's head turns
about stands over the drone's middle, with its cable side to the nose, so its zero points to the left (yaw -90). While
a frame is being changed, its table is marked provisional in its file, and `layout` then says so behind the table's
name.

- **To change them on one drone, without building:** `layout set 1 80 100 -20 60 0 45` puts sensor 1 80 mm forward,
  100 to the right, 20 up, looking to 60 degrees and turned by 45. `layout turn 1 on` adds the half turn of a board
  that hangs upside down; `layout roll 1 -45` changes only the turn. Then `save`. `layout` shows the result.
- **For all drones:** change the table in `layouts/dragon_s.h` or `layouts/dragon_l.h`. The turn is the column
  `roll`: 4500 is 45 degrees clockwise, -4500 the other way. `tests/test_airframes.c` holds the CAD's own table on
  purpose a second time and fails until it agrees. Then build and flash. Boards take over the new numbers by
  themselves; one on which you have moved a sensor by hand keeps its own until you type `layout s` or `layout l`.
  Last, renew the table of blind regions below with `python tools/ring_gaps.py`.

A centimetre more or less does not matter; a wrong direction or a swapped port does. Do the hand test of
section 2 again after every change.

### Zones that see the drone itself

A guard or a propeller tip in a sensor's view would be a false obstacle. Three ways to switch single zones off:

- `layout learn` finds them on the finished drone (section 2) and is the best one. `save` keeps the result.
- By hand, `layout mask 1 0100000000000000`: two digits for each row of the picture from the top. In each pair 01 is
  the leftmost column, 02 the next, then 04, 08, 10, 20, 40, 80; add them for several.
- For all drones: the last column of the layout table, for example `{0x01}` instead of `{0}`.

On a corner board the zone at the left end of the top row looks highest. That is the one that may see a propeller
tip on **Dragon-L**: by the CAD the tips pass 83 mm from the sensor, 39 degrees above the horizon and 0.2 degrees
inside the picture's upper corner, or deeper by ST's own numbers, which end at 45 degrees. If `layout learn` confirms
it, write `{0x01}` for ports 1, 2, 4 and 5 there, or `{0x03, 0x01}` if the two zones next to it see them too. Readings
below 100 mm are ignored anyway (`ranging limits`).

### How far the ring sees

ST's data sheet of the VL53L7CX (DS13865 Rev 8, page 22), 8 x 8 zones as used here, 15 pictures per second, a flat
target that fills the whole view, seen in 90 % of the pictures. Typical value, in brackets the lowest one:

| Target | Zones | Dark | 5,000 lux, a dull day |
|---|---|---|---|
| white, reflects 88 % | in the middle | 2.0 m (1.7) | 0.5 m (0.4) |
| | in the corners | 1.9 m (1.1) | 0.5 m (0.4) |
| light grey, 54 % | in the middle | 1.6 m (1.5) | 0.4 m (0.4) |
| | in the corners | 1.6 m (1.1) | 0.4 m (0.4) |
| grey, 17 % | in the middle | 0.8 m (0.7) | 0.35 m (0.25) |
| | in the corners | 0.75 m (0.45) | 0.25 m (0.2) |

In the sun, with up to 100,000 lux, it is less; ST states no number. A thin thing does not fill a zone, so it is seen
from nearer still. With 4 x 4 zones, which this firmware does not use, the reach would be 0.5 to 0.65 m on a dull day
and 1.4 to 3.5 m in the dark. Typically the corner zones reach nearly as far as the middle ones, but the weakest
sensors lose a third there in the dark, and a dark thing in daylight is seen from 30 % nearer. That matters, because
the view between two neighbours rests on corner zones.

**Reckon with 0.3 m by day and 0.8 m in dim light until you have measured yours.** In the simulator the ring alone
stopped both drones in front of a wall from 1 m/s with 0.8 m of reach, and only from 0.3 m/s with 0.3 m, each time
with a few centimetres to spare. So by day it is a last net for something that almost touches the drone, not a
reason to fly faster. Measure like this, propellers off:

1. Put the drone on the edge of a table in front of a wall, sensor 0 looking squarely at it, 0.3 m from the wall to
   the sensor's face. Use a white wall first, then hang a dark grey blanket over it, large enough to fill the picture.
2. Type `ranging show 0` ten times. The wall counts as seen if at least 9 of 10 zones show its distance, 10 % more or
   less, in 9 of the 10 pictures. `---` means nothing seen, `???` unsure.
3. Go on with 0.4, 0.5, 0.65, 0.8, 1, 1.5 and 2 m. The reach is the last distance at which the wall still counted.
   From 1.5 m on the lowest rows see the floor; leave them out.
4. Repeat it with sensor 1 and look at the picture's four corners: there the reach may be shorter. The shorter one
   counts.
5. Do all this **by day**, in the brightest light you want to fly in, sunny side of the house at noon, and in **dim
   light**: a room in the evening, or outside well after sunset (less than 100 lux; a light-meter app is good enough).
6. Enter the smaller of the two targets' values in the app: Settings, "Ring sensors, by day" and "in dim light".

### Where the ring is blind

- **Between two neighbours, close to the drone.** The corner boards stand on a corner because upright ones left a strip
  between neighbours that never ended, 9 to 24 cm wide, and a post in it stayed invisible. Now the pictures overlap
  at the drone's height, and what is left is a triangle. Calculated from the tables by `tools/ring_gaps.py`, for a
  view of 60 degrees; distances from the middle of the drone, heights above (+) and below (-) it:

  | Drone | Between the sensors, at | A line: blind up to | A post of 10 cm: blind up to | Seen at 1 m | At 2 m |
  |---|---|---|---|---|---|
  | Dragon-S | 30 and 330 degrees | 0.70 m | under 0.25 m | +14 to -11 cm | +35 to -32 cm |
  | Dragon-S | 90 and 270 degrees | 0.72 m | 0.41 m | +8 to -4 cm | +28 to -25 cm |
  | Dragon-S | 150 and 210 degrees | 0.70 m | under 0.25 m | +14 to -11 cm | +35 to -32 cm |
  | Dragon-L | 30 and 330 degrees | 0.90 m | 0.28 m | +8 to -13 cm | +29 to -34 cm |
  | Dragon-L | 90 and 270 degrees | 0.84 m | 0.53 m | +1 to -6 cm | +22 to -26 cm |
  | Dragon-L | 150 and 210 degrees | 0.98 m | 0.35 m | +8 to -13 cm | +29 to -34 cm |

  Exactly in these directions the visible band starts from nothing and grows with the distance. **With the 0.3 m of
  daylight the ring sees nothing there**, because its reach ends inside the triangles.
- **Obliquely above and below, more than before.** On its own axis a corner sensor now sees 39 degrees up and down
  instead of 30, but beside the axis less: 29 degrees at 13 degrees beside it, 18 at 25 degrees, 12 half-way to the
  neighbour, where an upright board had 27. So a branch or a table top that sticks out obliquely above, between two
  sensors, is found later or not at all. The scanner does not see it either. On the axis it is the other way round: a
  ceiling less than a metre above the drone now counts as an obstacle ahead, if the ring reaches it, and the drone
  gets slow (in the simulator 0.6 to 1.3 m in 5 s instead of 4.5 m).
- **The top sensor** sees 30 degrees to each side of the vertical, and no farther than the others: by day 0.3 m.
- **It invents a ceiling beside a wall.** A tall wall beside the drone reaches into the top sensor's view and is
  reported as a ceiling at about twice the distance of the wall, if the sensor reaches that far. The flight controller
  may then refuse to climb close to a wall.

The scanner has no gaps, but it sees only what crosses its own height.

## 7. LiDAR and servo

The scanner is standard on both drones, and without a ring it is the drone's only eyes. **Supported:** LDROBOT
STL-27L (921600 baud), LD19 and STL-19P (230400 baud). The board finds out by itself which one is connected;
`lidar stl27l` or `lidar ld19` settles it. Do the cable test in section 4 of the board's guide first.

**Direction.** The LiDAR counts its angles clockwise from the small triangle on its cap, and seen from above its
plug is a quarter turn clockwise from that triangle (maker's drawings). With the plug to the nose, as on Dragon-L,
the triangle points to the left; with the plug to the right, as on Dragon-S, it points to the nose. The built-in
tables say so. Check it once:

1. Propellers off, battery or bench supply connected. 8 seconds later `lidar` must show about 10 turns per second.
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
| The tests themselves | 60 mistakes planted one at a time: boards turned the wrong way, rows taken for level, masks, the setting for the ring | all 60 noticed |
| Flight | the real ArduCopter 4.7.3 in its simulator, 96 checks | passed, see below |
| Firmware for the board | ESP-IDF v5.5.7, no warnings | 1,210,160 bytes, 38 % of its 3 MB slot; 61 % of the main memory in use before start-up |
| Firmware for the XIAO | the same | 1,208,288 bytes |
| Start-up, console, `ring off`, settings in flash, serial port | the firmware without its radio in Espressif's emulator (QEMU), 24 checks | passed |
| The build on GitHub | `.github/workflows/link-firmware.yml` | its steps were tried here one by one, but not the workflow itself and not Espressif's container |

Flights in the simulator, straight at a wall, and the phone never brakes. Closest distance in metres between the wall
and the drone's centre, the worst of 2 to 9 runs (all numbers, conditions and commands:
[tests/sitl/RESULTS.md](tests/sitl/RESULTS.md)):

| The scanner alone | 2 m/s | 3 m/s | 4 m/s | 5 m/s | 6 m/s | 8 m/s |
|---|---|---|---|---|---|---|
| Dragon-S, wall seen from 10 m (dim light) | 1.03 | 1.04 | 1.12 | | 1.03 | |
| the same, seen from 6 m (sun) | 1.07 | 1.07 | 1.05 | | | |
| Dragon-L, seen from 10 m | 2.11 | 2.12 | 2.15 | 2.15 | 2.11 | **hit** |
| the same, seen from 6 m | 2.12 | 2.11 | 2.00 | 0.66 | | |

| The ring alone | 0.3 m/s | 0.5 m/s | 1 m/s | 1.5 m/s | 2 m/s | 3 m/s |
|---|---|---|---|---|---|---|
| Dragon-S, reach 2 m (white wall in the dark) | 1.11 | 1.08 | 1.08 | 0.90 | 0.60 | **hit** |
| reach 0.8 m (planned for dim light) | 0.73 | 0.63 | 0.29 | **hit** | **hit** | |
| reach 0.3 m (planned for day) | 0.23 | **hit** | **hit** | **hit** | **hit** | |
| Dragon-L, reach 2 m | 1.96 | 1.85 | 1.46 | 0.98 | 0.61 | **hit** |
| reach 0.8 m | 0.80 | 0.68 | 0.33 | **hit** | **hit** | |
| reach 0.3 m | 0.30 | **hit** | **hit** | **hit** | **hit** | |

The margin set is 1 m (S) and 2 m (L), the body ends 0.15 m and 0.28 m from the centre. This is the last line of
defence; the app flies slower than that (DESIGN.md section 6).

- **A post 10 cm thick exactly between two sensors of the ring** is seen: no hit up to 1.5 m/s with 2 m of reach. With
  the corner boards upright, as they were, 8 of 12 cases ended with a hit.
- **Lost phone:** the flight controller turned back 3.1 s after the phone's last heartbeat while the board went on
  sending its own heartbeats and obstacle messages. With the heartbeat rule broken on purpose it never noticed.
- **Arming** is refused while the scanner is silent and no ring is fitted, with a dead sensor in the ring, without
  obstacle messages, or with something 0.45 m in front.
- **The scanner falls silent in flight:** no reaction. A drone held in front of a wall moved on after 2.4 s.
- **A position target behind a tree** is flown straight into the tree, because the stop function works for velocity
  orders only. ArduPilot's own path planner is off in our settings: with the scanner it went round a tree, but at
  4 m/s and with a small margin it flew through a wide wall, and with the ring alone it hit in 3 of 4 flights.

**Only real hardware can show:**

- the board itself: supplies, pins, the USB connection, the emulator does not have them;
- Bluetooth: whether the iPhone accepts the 15 ms interval and long packets, how much really gets through, the
  range, and what motors, ESC and Wi-Fi do to it;
- pairing with a real iPhone;
- the ring: its reach by day and in dim light (section 6), on dark or wet surfaces, crosstalk between neighbours, the
  order and orientation of the zones, whether distances are measured straight ahead or along the slanted ray, rain,
  dust, and whether propellers get into its view;
- the bus: the real clock with these cables, ST's program upload, unplugging in flight;
- the scanner: its reach in the sun, real brightness, false returns, vibration;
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
| `tests/`, `tools/` | tests; scripts for the message table, the test data and the table of blind regions |

## 11. Licences of other people's work

| What | Where | Licence |
|---|---|---|
| ST's VL53L7CX Ultra Lite Driver 2.0.0, unmodified | `esp/components/vl53l7cx/st/`, from <https://github.com/STMicroelectronics/x-cube-tof1>, commit c12709c3ac802d91dd2a215178f53cb94c024709 | BSD 3-Clause, Copyright 2022 STMicroelectronics. Text: `LICENSE.md` beside the code. It allows passing on source and binary, for any hardware; the notice must go with both, so the download from GitHub contains it |
| ESP-IDF with FreeRTOS, NimBLE and its other parts | not in this repository, but in the built firmware | Apache 2.0 and others, listed in ESP-IDF's documentation under "Copyrights and Licenses" |

`core/dl_msg_table.c` was generated from MAVLink's message definitions with `tools/gen_msg_table.py`. The LiDAR's data
format was taken from LDROBOT's manuals and software; none of its code is used.
