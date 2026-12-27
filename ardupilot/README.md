# Flight controller: settings, guard script, tests

Both drones run stock **ArduCopter 4.7.x** (board target `MicoAir743v2`). Nothing in ArduPilot is patched.
What makes a Dragon a Dragon is in this folder:

| Path | What it is |
|---|---|
| `params/00_common.parm` | Settings shared by both drones |
| `params/10_dragon_s.parm`, `10_dragon_l.parm` | Settings per drone |
| `params/15_*_tune.parm` | Control gains computed from the simulator model (`sim/export_tune.py`). Starting points, not final |
| `params/20_batt_*.parm` | One file per battery pack. The app writes these values when you tell it which pack is fitted |
| `params/30_first_flights.parm` | Gentle limits for the first flights of a new build |
| `scripts/dragon_guard.lua` | Small script that runs inside the flight controller (see below) |
| `tools/load_params.py` | Writes the settings over USB and reads them back |
| `tools/check_params.py` | Checks every name and value against ArduPilot's own parameter list (runs in CI) |
| `tools/script_checksum.py` | Keeps the guard script and the settings in step (runs in CI) |
| `tests/test_config_sitl.py` | Flies both drones in ArduPilot's simulator with these settings and checks the behaviour below |

Everything here has been flown **only in the simulator**. The section "Not yet checked on hardware" lists what the
simulator cannot show.

## There is no remote control

The phone is the only pilot. The flight controller therefore has to do the right thing by itself whenever the
phone goes quiet, and the app has to follow a few rules so that it never works against the flight controller.

### What the flight controller does on its own

| Event | Reaction | Simulated result |
|---|---|---|
| No velocity command for 1 s | Stops and hovers | |
| No phone heartbeat for 3 s | Flies back along the path it came (SmartRTL) and lands; if it has no path, it lands | Reacts in 2.2 to 3.2 s |
| Phone comes back | Nothing: it finishes the return unless the app asks for control again | |
| Battery low (25 % left, or low voltage) | Same return | |
| Battery critical (12 to 15 % left) | Lands at once | |
| Fence crossed (height, or distance from the start) | Same return | |
| Position estimate bad | Lands | |
| GPS lost, ground within the height sensor's range | Guard script changes to the optical-flow sensor; the drone holds its place | Drift 1 m (from 4 m on Dragon-S, 9 m on Dragon-L) |
| GPS lost higher up | Lands without a position: **it drifts with the wind** until the ground comes into the height sensor's range; then the guard script puts it on optical flow and restarts the landing | 5 m/s wind, from 10 m: 32 to 54 m of drift (Dragon-S); from 40 m: 150 to 180 m. From 40 m in 8 m/s (Dragon-S) and 10 m/s (Dragon-L) wind the flow sensor caught the drift in 6 of 6 landings with `EK3_FLOW_I_GATE` 1000, and in 1 of 6 with the default, where the drone touched down at wind speed |
| Standing on the ground but still "flying" (wind) | Guard script stops the motors | 4 to 6 s after touchdown, Dragon-S in 8 m/s and Dragon-L in 12 m/s wind; 12 to 14 s without a height reading |
| Crash or tip-over | Motors stop | |

### The guard script

ArduCopter has two gaps for a drone that nobody can take over by hand. Both showed up in the simulator, and no
setting closes them:

1. **After a landing in wind the motors keep running.** ArduCopter refuses to say "landed" while it is asked to
   lean more than 15 degrees, and a drone standing on the ground in wind keeps asking for more lean. In the simulator
   Dragon-S never stopped its motors in 8 m/s wind and Dragon-L never in 9 m/s or more.
2. **When GPS is lost, ArduCopter does not change to the optical-flow sensor by itself**, and its emergency landing
   then has no position: the drone goes with the wind.

`scripts/dragon_guard.lua` closes both and also levels the camera cradle when the phone is silent during a landing.
It is about 200 lines; read it before you trust it. It goes on the microSD card as `APM/scripts/dragon_guard.lua`.
The settings contain its checksum, so the drone **refuses to arm** if the file is missing, has been edited, or has
stopped. After editing it, run `python3 tools/script_checksum.py --write` and load the settings again.

### Rules the app follows

These come from simulator flights in which each rule was broken on purpose. They are requirements for the app
(`ios/`), listed here because the reasons are in the flight controller.

| # | Rule | What happened without it |
|---|---|---|
| P1 | Send heartbeats only while the control loop has run within the last second, never from a separate timer | A frozen app with a live timer left the drone hovering with no failsafe for as long as tested |
| P2 | If the flight mode changes and the app did not ask for it, the session is over. After that the app may send only Land, Brake or the return, and takes control again only when the user says so. If nobody says anything for 60 s it starts the return. On a low battery it sends nothing: the flight controller's own battery failsafe acts | An app that kept taking control back flew 250 m out through a 60 m fence |
| P3 | Move the drone with velocity commands only, never with position targets | The flight controller's obstacle stop acts on velocity commands only. Position targets, returns and take-off went through a reported wall |
| P4 | Clamp the speed in the last function before sending | `WP_SPD` does not limit the phone's commands: Dragon-L was asked for 18 m/s and flew 18.4 |
| P5 | Near obstacles fly no faster than the sensors allow (the tracking core computes this from sensor reach, 0.55 s / 0.95 s reaction and 1.9 / 4.0 m/s² braking for Dragon-S / L; the reaction is the flight controller's 0.25 / 0.65 s plus up to 0.3 s for the age of the reading and the way through the phone). Stop when obstacle data is older than 0.5 s | With a wall first seen at 3.5 m both drones stopped from 2 m/s, came within 0.8 to 1.2 m from 3 m/s and hit it from 4 m/s |
| P6 | Before take-off, look up: the upward sensor must show clear space above the take-off height. Send no velocity command until the take-off height is reached | Take-off went through a ceiling reported at 3 m. A velocity command during take-off cancels the take-off |
| P7 | Level the cradle, then land in Land mode. If the height sensor says "standing" and the vertical speed is under 0.25 m/s for 3 s while the motors still run, send the forced disarm. Use the vertical speed only: without GPS the sideways estimate creeps while the drone stands still. Never send it in any other situation | Same gap as the guard script; the app is the second line |
| P8 | Outdoors, arm only when GPS is in use. Where GPS is weak, stay within the height sensor's range (4 m Dragon-S, 9 m Dragon-L). For a start without GPS, send the phone's location as the map origin first | Above that range a GPS loss is a drift with the wind |
| P9 | Set the home point only with an explicit position, with the drone's own take-off altitude, never the phone's. Reject a jump of more than 10 m. Send "home = here" before every arming. Do not put home on top of the user: use a point on the drone's own recent path at least 5 m from them | One bad phone fix 300 m away made the drone land on the spot; 81 m away, it flew there. A return lands exactly on the home point |
| P10 | When home follows the user (open-country sessions), change `FS_GCS_ENABLE` to 1, `FENCE_ACTION` to 1 and `BATT_FS_LOW_ACT` to 2 together, and all three back afterwards | With only two changed, a low battery retraced a 500 m path, crossed the moved fence, turned round and used three times the charge |
| P11 | End the shot and return at the message "SmartRTL Low on space" (not in sessions where home follows the user: those do not retrace) | The path memory holds about 2.3 km of wandering; when it is full a lost phone means landing on the spot |
| P12 | Arm only from the phone, after it has sent heartbeats | The lost-phone failsafe starts only after it has heard the phone once |
| P13 | Arm only when the guard script reports (`DGUARD` value once a second) and obstacle data is fresh | |

The optional laptop link (Wi-Fi, see `docs/dragon-link.md`) passes only Land and Brake to the flight controller and
must not use system id 255, which is the phone's: QGroundControl uses 255 by default and would hide a dead phone.

## Battery settings

The flight controller counts the charge used since power-up and assumes the pack was full. So:

- **Arm voltage** is 4.05 V per cell for Li-ion and 4.08 V for LiPo. A part-used pack is refused.
- **Low** (return) is 25 % left by the counter, or a resting voltage of 3.45 V per cell (Li-ion) / 3.73 V (LiPo).
- **Critical** (land now) is 12 % (Li-ion) or 15 % (LiPo) by the counter, or 3.35 V / 3.66 V per cell at rest.
- "At rest" means the flight controller adds back the voltage lost in the pack's resistance, which it estimates in flight.
- `MOT_BAT_VOLT_MIN` and `MOT_BAT_CURR_MAX` hold the motors back before the pack sags too far. The wind figures in
  `sizing/README.md` include this.

The voltage numbers come from typical cell curves. **Check them against one logged flight of your own packs** and
correct the counter with a charger's mAh reading (`BATT_AMP_PERVLT`). The simulator cannot settle them: its
battery follows one built-in curve. With that curve the Li-ion levels acted at 19 to 21 % left (low) and 14 to
16 % (critical), close to what is meant, and the LiPo low level acted with 43 % left, which is far too early
if a real LiPo behaved like that. If your LiPo flights end with a return at around 40 % by the charger's
count, lower `BATT_LOW_VOLT` in steps of 0.1 V per pack.

## Setting up a new flight controller

Props off for every step until the last one. You need the Mac, a USB-C cable and a microSD card.

1. **Firmware.** Check that the board reports ArduCopter 4.7.x for target `MicoAir743v2` (QGroundControl shows it on
   connect). If not, flash it with QGroundControl. A board flashed with target `MicoAir743-AIO` has different serial
   port numbers and will not match these files.
2. **Guard script.** Copy `scripts/dragon_guard.lua` to the card as `APM/scripts/dragon_guard.lua`.
3. **Settings.** `pip install pymavlink pyserial`, then

   ```
   python3 tools/load_params.py --connect /dev/tty.usbmodemXXXX --drone s --battery liion --extra 30_first_flights.parm
   ```

   (`--drone l` for Dragon-L.) The tool writes, restarts the board, writes again and reads everything back.
4. **Level and compass.** In QGroundControl run the accelerometer and compass calibrations. Then check that
   `COMPASS_PRIO1_ID` is the compass in the GPS module ("external"): the settings switch the others off, and the
   larger board has a second compass right next to the power wiring.
5. **Horizon.** Tilt the drone by hand: nose down must show as nose down, right side down as right. If not, the
   board is mounted turned: set `AHRS_ORIENTATION` and repeat step 4.
6. **Motor order and direction, one motor at a time** (QGroundControl motor test, a few percent). The settings
   assume the Betaflight order. Do not skip this: a wrong order flips the drone at take-off.
7. **Sensors.** Move the drone by hand over a patterned floor: the flow readings must follow the direction of
   movement, and the height reading must match a ruler. Measure the height reading with the drone standing on its
   legs and put it into `RNGFND1_GNDCLR`. The guard script uses it to know that the drone stands.
8. **Cradle.** Command level, straight down and fully up. Set `SERVO5_MIN`, `SERVO5_MAX` and `SERVO5_REVERSED` so
   the angles are right. Watch the compass heading while the cradle moves with the phone in it: it should not
   change by more than a few degrees.
9. **Failsafes on the bench.** With the app connected: arm (props still off), quit the app, and watch the mode
   change to SmartRTL or Land within about 3 s. Pull the card out and check that arming is refused.
10. **First flights** with `30_first_flights.parm` loaded: wind below 4 m/s, short grass, nobody nearby. Start
    with a one-metre hover and a landing. When the drone has shown that it flies well, load the settings again
    without `--extra`.

### Tuning without a remote

The gains in `15_*_tune.parm` are computed from the model and held up in the simulator with half the inertia,
1.4 times the thrust and slower motors. They are a starting point. ArduPilot's automatic tuning normally needs
sticks. It worked in the simulator without them like this, and the app's tuning helper does the same steps:

1. Calm air. Take off to 10 m.
2. Send "sticks centred" (`RC_CHANNELS_OVERRIDE`, channels 1 to 4 = 1500) ten times a second from the phone.
3. Change to Loiter, then to AutoTune, and wait for "AutoTune: Success" (about 4 minutes per run).
4. Lower channel 3 to land **while still in AutoTune**; on disarm the new gains are saved.

If the phone drops out, the lost-phone return starts after about 3 s and the old gains stay.

A simulator cannot show frame vibration or motor noise, which is what tuning is really about. If the first hover
looks nervous or sounds rough, stop and ask someone who tunes ArduPilot multirotors. An inexpensive radio
(about $85 with its receiver, plugged into the free port `SERIAL6`: set `SERIAL6_PROTOCOL` 23, `RC_OPTIONS` 32,
`FS_THR_ENABLE` 1) gives a helper a way to take over during these first flights. The drones do not need it afterwards.

## Known limits

- **Nobody can take over by hand.** If the app and the flight controller both get it wrong, there is no third line.
- **GPS loss above the height sensor's range is a drift with the wind** until the ground comes into range.
- **Returns do not look at obstacles.** They retrace the path already flown, within about a metre. Something that
  moved into that path since is not avoided.
- **The guard script's motor stop needs a height reading or 10 s of stillness.** In long grass with a dead phone
  the motors run up to 10 s longer.
- **Landing in strong wind can tip the drone over.** The simulator keeps it upright; a real one may not stay so.
- **A landing after a GPS loss can be fast sideways.** From 10 m Dragon-S touched down at 0.1 to 2.8 m/s
  sideways in the simulator, and the spread is not explained. Expect a tip-over in that case.
- **The flight controller's own path planner is off** (`OA_TYPE` 0), so its returns do not go round things.
  In the simulator, with a perfect sensor ring, it went round a tree, two walls and a dead end in 16 of 16
  returns at 2 m/s and flew through them in 22 of 24 at the present return speeds. It is worth a trial once
  the real ring has been measured, and only together with `WP_SPD` and `RTL_SPEED_MS` of 2 or less.

## Not yet checked on hardware

Board target and mounting angle; current-sensor scale; the flow sensor's axes, units and quality scale; motor
RPM telemetry from the ESCs and the noise filter against real vibration; Li-ion voltage curves (the simulator uses
a LiPo curve); compass error next to the 6S wiring; obstacle sensor range in sunlight; optical flow over grass,
water or at dusk; the guard script's memory and time on the real processor.

## Running the checks

```
python3 tools/check_params.py            # names and ranges
python3 tools/script_checksum.py         # script and settings agree
cd tests && python3 test_config_sitl.py  # needs the simulator: see sim/README.md
cd tests && python3 test_config_sitl.py --by-hand   # two timing-sensitive checks per drone, on a quiet machine
```
