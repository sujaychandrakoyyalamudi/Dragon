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
| `tools/reserve.py` | The battery level a flight needs, from how far and how high it may go (rule P15; checked in CI with the settings) |
| `tests/test_config_sitl.py` | Flies both drones in ArduPilot's simulator with these settings and checks the behaviour below |

Everything here has been flown **only in the simulator**. The section "Not yet checked on hardware" lists what the
simulator cannot show.

## The phone is the only pilot

There is no remote control for flying, only a stop switch (see "Stop switch"). The flight controller therefore has to
do the right thing by itself whenever the phone goes quiet, and the app has to follow a few rules so that it never
works against the flight controller.

### What the flight controller does on its own

| Event | Reaction | Simulated result |
|---|---|---|
| No velocity command for 1 s | Stops and hovers | |
| No phone heartbeat for 3 s | Flies back along the path it came (SmartRTL) at up to 2 m/s, nose along the way, and lands; if it has no path, it lands | Reacts in 2.2 to 3.2 s |
| Stop switch: "land now" | Lands on the spot, whatever the drone was doing | Land mode 0.1 to 0.2 s after the switch |
| Stop switch: "motors off" | Motors stop, also in the air: the drone falls | 0.3 to 0.5 s |
| Stop switch radio silent in flight | Nothing | 12 s of silence and its return: no change |
| Phone comes back | Nothing: it finishes the return unless the app asks for control again | |
| Battery low (the charge that the way home needs, or low voltage: "Battery settings" below) | Same return | |
| Battery critical (12 to 15 % left) | Lands at once | |
| Fence crossed (height, or distance from the start) | Same return | |
| Obstacle data stops in flight | **Nothing**: the obstacle stop is simply gone. On the ground: no arming ("PRX1: No Data") | The phone must stop by itself (P5) |
| Position estimate bad | Lands | |
| GPS lost, ground within the height sensor's range | Guard script changes to the optical-flow sensor; the drone holds its place | Drift 1 m (from 4 m on Dragon-S, 9 m on Dragon-L) |
| GPS lost higher up | Lands without a position: **it drifts with the wind** until the ground comes into the height sensor's range; then the guard script puts it on optical flow and restarts the landing | 5 m/s wind, from 10 m: 32 to 54 m of drift (Dragon-S); from 40 m: 150 to 180 m. From 40 m in 8 m/s (Dragon-S) and 10 m/s (Dragon-L) wind the flow sensor caught the drift in 6 of 6 landings with `EK3_FLOW_I_GATE` 1000, and in 1 of 6 with the default, where the drone touched down at wind speed |
| Standing on the ground but still "flying" (wind) | Guard script stops the motors | 4 to 6 s after touchdown, Dragon-S in 8 m/s and Dragon-L in 12 m/s wind; 12 to 14 s without a height reading |
| Crash or tip-over | Motors stop | |

### The guard script

ArduCopter has three gaps for a drone that is flown by a phone. All showed up in the simulator, and no
setting closes them:

1. **After a landing in wind the motors keep running.** ArduCopter refuses to say "landed" while it is asked to
   lean more than 15 degrees, and a drone standing on the ground in wind keeps asking for more lean. In the simulator
   Dragon-S never stopped its motors in 8 m/s wind and Dragon-L never in 9 m/s or more.
2. **When GPS is lost, ArduCopter does not change to the optical-flow sensor by itself**, and its emergency landing
   then has no position: the drone goes with the wind.
3. **It arms without the stop switch**, unless a silent radio is also allowed to end the flight, which is not wanted.

`scripts/dragon_guard.lua` closes all three and also levels the camera cradle when the phone is silent during a landing.
It is about 300 lines; read it before you trust it. It goes on the microSD card as `APM/scripts/dragon_guard.lua`.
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
| P5 | Near obstacles fly no faster than the sensors allow (the tracking core computes this from sensor reach, 0.55 s / 0.95 s reaction and 1.9 / 4.0 m/s² braking for Dragon-S / L; the reaction is the flight controller's 0.25 / 0.65 s plus up to 0.3 s for the age of the reading and the way through the phone). Stop when obstacle data is older than 0.5 s | The flight controller's own stop, wall first seen at 6 m (scanner by day): from 4 m/s it stops 1 m (Dragon-S) and 2 m (Dragon-L) away. From 5 m/s Dragon-S came to 0.1 to 0.5 m from its centre, which is contact (4.5 m/s: 0.9 m), and Dragon-L to 0.5 to 1 m. From 6 m/s both hit. First seen at 0.3 m (all that the ring sees in daylight): it hits at every speed, also at 0.3 m/s |
| P6 | Before take-off the owner looks up, and the app asks for it: by day nothing on the drone sees above (the ring's upward sensor, if fitted, reaches 0.2 to 0.5 m in daylight). Send no velocity command until the take-off height is reached | Take-off went through a ceiling reported at 3 m. A velocity command during take-off cancels the take-off |
| P7 | Level the cradle, then land in Land mode. Send the forced disarm only when all of this holds for 3 s while the motors still run: the flight controller itself reports that it is landing or on the ground; the height sensor says "standing"; that reading fits the drone's own height within 1 m (one that does not fit for a second is a covered sensor: do without it); the vertical speed is under 0.25 m/s. Use the vertical speed only: without GPS the sideways estimate creeps while the drone stands still. Never send it in any other situation | Same gap as the guard script; the app is the second line. Without the first and third condition a covered height sensor stopped the motors in the air, on the level flight home, in 4 of 4 simulated flights of the app |
| P8 | Outdoors, arm only when GPS is in use. Where GPS is weak, stay within the height sensor's range (4 m Dragon-S, 9 m Dragon-L). For a start without GPS, send the phone's location as the map origin first | Above that range a GPS loss is a drift with the wind |
| P9 | Set the home point only with an explicit position, with the drone's own take-off altitude, never the phone's. Reject a jump of more than 10 m. Send "home = here" before every arming. Do not put home on top of the user: use a point on the drone's own recent path at least 5 m from them | One bad phone fix 300 m away made the drone land on the spot; 81 m away, it flew there. A return lands exactly on the home point |
| P10 | When home follows the user, change three settings together, and all three back afterwards. **Walk in open country** (open-field mode): `FS_GCS_ENABLE` 1, `FENCE_ACTION` 1, `BATT_FS_LOW_ACT` 2: a straight return to the moved home. Allow it only with a working scanner, and let the app fly the return itself as long as the phone lives. **Walk among obstacles** (careful mode): `FS_GCS_ENABLE` 5, `FENCE_ACTION` 2, `BATT_FS_LOW_ACT` 1: the drone lands where it is | With only two changed, a low battery retraced a 500 m path, crossed the moved fence, turned round and used three times the charge. The straight return is the only time the flight controller flies a line that was never flown, and it begins with a climb to 5 m: nothing on the drone sees upward, so under trees it must not happen. Retracing is no answer on a walk either: the drone would fly back along the trail, out of its owner's sight, at head height. Landing on the spot was flown for a dead phone, a low battery and the fence: down within 0.3 m, no climb |
| P11 | End the shot and return at the message "SmartRTL Low on space" (not in sessions where home follows the user: those do not retrace) | The path memory holds about 2.3 km of wandering; when it is full a lost phone means landing on the spot |
| P12 | Arm only from the phone, after it has sent heartbeats | The lost-phone failsafe starts only after it has heard the phone once |
| P13 | Arm only when the guard script reports (`DGUARD` value once a second), `DSTOP` is 1 and the scanner's data is fresh | The flight controller refuses to arm when no obstacle data arrives at all, but the upward sensor alone satisfies it: a dead scanner must be caught by the link board or the app |
| P14 | Once `DSTOP` has shown 2 or 3 in flight, somebody has used the stop switch: send no velocity, no mode and no return, also not after the 60 s of P2 and not when the value goes back to 1, until the motors are off | The return after 60 s would end a landing that somebody asked for: from the fence height the landing takes about that long |
| P15 | Fence and battery level belong together. Before arming, set `FENCE_RADIUS`, `FENCE_ALT_MAX` and `BATT_LOW_MAH` for the limits of the flight at hand (`tools/reserve.py`; fence radius = the limit + `FENCE_MARGIN`, fence height = the limit + 5 m) and write the files' values back afterwards. Start with 30 m out and 15 m up on Dragon-S and 60 m and 40 m on Dragon-L; the owner may widen a flight up to the files' fence and is told what it costs. Never lower the level without the fence. On a walk in open country (P10) the radius is that of the fence round the moved home and the height is the app's greatest height above the owner's feet plus 5 m, while `FENCE_ALT_MAX` keeps the files' value because the ground rises; on a walk among obstacles the drone lands where it is, so the level is the formula's lowest | The files' level is for the far corner of the whole fence and costs every flight 1 to almost 4 minutes. With the smaller fence and its level both drones got home from the far corner of the smaller flight on the reserve (flown, each drone with its standard pack) |

The optional laptop link (Wi-Fi, see `docs/dragon-link.md`) passes only Land and Brake to the flight controller and
must not use system id 255, which is the phone's: QGroundControl uses 255 by default and would hide a dead phone.

## Stop switch

If the app fails in flight, nobody can stop the drone with the phone. For that case the owner carries a small radio
(RadioMaster Pocket, ExpressLRS 2.4 GHz) and the drone has a receiver on `SERIAL6` (RP1 V2 in Dragon-S, RP3 V2 in
Dragon-L). It cannot fly the drone. It does two things:

| Channel | What | On the handset |
|---|---|---|
| 6 | **Land now** (`RC6_OPTION` 18). The drone stays in Land when the switch goes back | Two-position switch that stays where it is put (SA) |
| 7 | **Motors off** (`RC7_OPTION` 81). In the air the drone falls. The motors stay off when the button is released | Guarded: the spring button SE held for 1 s, and only while "land now" is on |
| 8 | Sign of life: changes every second | Made by the handset itself |
| 1 to 4 | Nothing | No stick is assigned |

- **No arming without it.** The guard script refuses to arm until it hears the sign of life, with both switches off.
- **In flight a silent radio changes nothing**: switched off, out of range or empty, there is no failsafe and no mode
  change. Coming back changes nothing either. If a switch was moved in between, it acts when the radio is heard again.
- **The sticks do nothing**, wherever they stand, in Guided, Land, SmartRTL, RTL and Brake (`RC1/2/4_*`: the dead
  zone covers the whole range). Without these settings they turned the drone by up to 108 degrees and pushed it 2 to
  4 m off its landing point in the simulator.
- **Handset lost or its battery empty during a trip: the drone does not arm.** One setting lets you fly without a stop
  switch: `SERIAL6_PROTOCOL` -1, then restart the board. That is at your own risk: nobody can then stop the drone when
  the phone has failed. It is not the default and should not stay that way. This version of the app does not start
  in that state either (`DSTOP` 5): it wants a stop switch that reports ready.

**What the app reads.** The guard script sends the value `DSTOP` (`NAMED_VALUE_FLOAT`) once a second and at every
change: 0 = not heard for 5 s, 1 = heard and both switches off, 2 = "land now" is on, 3 = "motors off" is on,
4 = the switch channels are not set up in the handset, 5 = flying without a stop switch (`SERIAL6_PROTOCOL` -1).
The app starts only with 1. `RC_CHANNELS` also carries the switch positions (`chan6_raw`, `chan7_raw`: about 1000 is
off, 2000 is on), but it keeps the last value when the radio goes silent, and so does the receiver bit in `SYS_STATUS`.

**Setting up the handset (EdgeTX), once:**

1. New model, internal ExpressLRS module, bound to the receiver. Delete all four stick lines on the mixer page.
2. Logical switches: `L1` = AND, SA down, SE down, delay 1.0 s. `L2` = Timer, 1.0 s on, 1.0 s off.
3. Mixer: channel 6 = SA. Channel 7 = MAX with weight -100, plus a second line MAX, weight 100, switch `L1`, "Replace".
   Channel 8 the same with `L2`. Leave channel 5 at -100: ExpressLRS reads it as its own "armed" switch.
4. ExpressLRS menu: **Telem Ratio Off**, so that the receiver does not transmit 10 to 20 cm away from the phone's
   Bluetooth and the Remote ID module. Dynamic power needs telemetry, so switch it off and choose a fixed power
   (100 mW is plenty for 150 m). The handset then shows no signal strength: `DSTOP` in the app does that job.
5. Receiver (its web page): switch the automatic Wi-Fi off. Otherwise a receiver that has not heard its handset about
   a minute after power-up opens a Wi-Fi network in the same band and may no longer listen for the handset. Until that
   is done, switch the handset on before the drone. If the page offers a choice for lost signal, choose "no pulses".

The handset and receiver steps have not been tried on the real parts, and menu names differ between versions. The
flight-controller side has been flown in the simulator with the receiver's own data format.

## Battery settings

The flight controller counts the charge used since power-up and assumes the pack was full. So:

- **Arm voltage** is 4.05 V per cell for Li-ion and 4.08 V for LiPo. A part-used pack is refused.
- **Low** (return) in the files is 56 % left by the counter on Dragon-S, 39 % on Dragon-L's Li-ion pack and 73 % on
  its LiPo pack, or a resting voltage of 3.50 V (Li-ion) or 3.73 V (LiPo) per cell. The return is slow and may be
  against the wind, so it has to start early (table below). That level is for the far corner of the whole fence. A
  flight that stays close and low gets a lower one from the app, together with a smaller fence ("The level follows
  the fence" below).
- **Critical** (land now) is 12 % (Li-ion) or 15 % (LiPo) by the counter, or 3.35 V / 3.66 V per cell at rest.
- "At rest" means the flight controller adds back the voltage lost in the pack's resistance, which it estimates in flight.
- `MOT_BAT_VOLT_MIN` and `MOT_BAT_CURR_MAX` hold the motors back before the pack sags too far. The wind figures in
  `sizing/README.md` include this.

The voltage numbers come from typical cell curves. **Check them against one logged flight of your own packs** and
correct the counter with a charger's mAh reading (`BATT_AMP_PERVLT`). The simulator cannot settle them: its
battery follows one built-in curve. With that curve the Li-ion voltage levels act a little early
(critical at 14 to 16 % left instead of 12). The LiPo low voltage acted with 43 % left: after the counter with the whole
fence (56 % on Dragon-S, 73 % on Dragon-L) and before it on the close flights (36 % and 41 %). If your LiPo flights end with a return clearly earlier than the counter's level, lower `BATT_LOW_VOLT` in
steps of 0.1 V per pack.

**Is "low" early enough for the slow return?** The worst case: the phone is dead, the drone is at the fence and just
below the ceiling (Dragon-S 58 m out and 55 m up, Dragon-L 148 m and 105 m), the pack's rated wind blows against the way
home, the low level is reached right there, and the way out bent every few metres, so that the retraced path is 1.5
times as long and is flown at 1.5 m/s.

- **The time** comes from simulator flights of that, in 7 m/s (Dragon-S) and 11 m/s (Dragon-L): 108 s and
  216 s. Dragon-L's LiPo pack is rated for 13 m/s; that wind was not flown, and its charge is reckoned for it. All of them (straight and winding path, each pack) landed within 0.3 m of home. The LiPo packs were flown
  without the voltage levels, because the simulator's battery curve does not fit a LiPo.
- **The charge** comes from the performance model, because the simulator does not charge for flying against wind:
  the battery current at the rated wind plus the 2 m/s of the return, with 20 % of the pack left. In the simulator
  Dragon-L drew 14 A on these returns; the model says 19.5 A.

| Pack | Rated wind | Current against it at 2 m/s | Way home from the far corner | `BATT_LOW_MAH` | Left at home |
|---|---|---|---|---|---|
| S LiPo 1800 | 7 m/s | 24.0 A | 720 mAh | 1000 | 16 % |
| L Li-ion 4500 | 10 m/s | 19.5 A | 1170 mAh | 1750 | 13 % |
| L LiPo 2200 | 13 m/s | 21.0 A | 1260 mAh | 1600 | 15 % |

"Critical" (land now) is 12 % on Li-ion and 15 % on LiPo, so each row ends just above it. The whole fence takes
three quarters of Dragon-L's LiPo pack: a flight to the far corner of the fence in 13 m/s of wind is not one that
pack can make, and the app starts every flight with the closer one below. With the levels of the first design
(1125 and 550 mAh) and the slow return, Dragon-L came down 11 m (Li-ion) and 57 m (LiPo) from home in the simulator.

**Dragon-S has one pack.** A 4S Li-ion pack of 3000 mAh was planned for longer flights and was dropped. The drone
came out about 170 g heavier than planned (0.91 kg with its wires: the scanner, and the guards above the propellers
and the other changes after the safety review); near its end that pack would hold 1.2 times the drone's weight
(the LiPo pack: 2.1), and its XT30 plug is rated for 15 A where the hover takes 23 A (model). The hover current of
the first flights still matters: the model says 20.3 A on a half-used pack, and 23 A or more means the drone takes
over 12 % more power than planned (`docs/flight-test-plan.md`, stage 2).

**The level follows the fence.** Most flights stay far inside the fence, and the level for its far corner would cost
each of them 1 to almost 4 minutes. So the app sets the fence and the level together for the flight at hand (rule P15), and
`tools/reserve.py` is the one place that says how:

```
seconds home = metres from the start x 1.0        (a winding path is 1.5 times as long and is flown at 1.5 m/s)
             + (height - LAND_ALT_LOW_M) / WP_SPD_DN + LAND_ALT_LOW_M / 0.5
             + 8                                   (turning round, the wait above home, the motor stop)
BATT_LOW_MAH = BATT_CRT_MAH + amps x seconds / 3.6, rounded up to 50, and at least 22 % of the pack
amps         = the current against the pack's rated wind, from the table above: 24.0 (S), 19.5 (L Li-ion),
               21.0 (L LiPo)
```

`tools/reserve.py` reads the rated winds from `sim/results/ratings.json` and the currents from
`sizing/results/lean_vs_airspeed.json`, so the levels follow when a drone's weight or rating changes, and
`check_params.py` fails when a battery file no longer fits.

| Pack | Whole fence | Level | Minutes in the air | The flight the app starts with | Level | Minutes in the air |
|---|---|---|---|---|---|---|
| S LiPo 1800 | 58 m out, 55 m up | 1000 | 2.4 | 30 m out, 15 m up | 650 | 3.5 |
| L Li-ion 4500 | 148 m out, 105 m up | 1750 | 12.9 | 60 m out, 40 m up | 1100 | 15.9 |
| L LiPo 2200 | the same | 1600 | 3.1 | the same | 900 | 6.7 |

"Minutes in the air" is a hover in still air from a full pack until the level is reached and the drone turns back
(`tools/reserve.py` prints it). The app starts back about half a minute earlier, so that the flight ends by its
plan and not by this level (`ios/README.md`).

Below 22 % the Li-ion voltage level acts anyway, so the Li-ion levels stop there. The check suite flies the smaller
flight with each drone's standard pack: the level is reached at its far corner after a way out that bent every few
metres, with 7 m/s (Dragon-S) and 11 m/s (Dragon-L) against the way home. Both landed at home and never reached
"critical". Dragon-S took 45 to 48 s and Dragon-L 80 to 85 s in five runs, less than the formula's 53 and 96 s. With
the model's current that is at most 320 of the 380 mAh that the level leaves above "critical" on Dragon-S, and
460 of 560 mAh on Dragon-L. Dragon-L's LiPo level comes from the formula and was not flown.

**Near the end of the pack.** The suite also flies each drone with the thrust that its standard pack can still hold
when 20 % is left (`sim/vehicles/*20.yaml`), in the rough wind the pack is rated for. In 7 m/s Dragon-S moved 0.4 m
at most in 45 s, kept its height, and came home from 30 m out with the phone dead, leaning 34 degrees at most
(limit 35). In 10 m/s Dragon-L moved 1.0 m at most, sank 0.2 m, and came home from 60 m out in all 24 flights of
this check, never more than 0.5 m below the height it had to hold. In 20 of them it leaned 38 to 44 degrees at most
(limit 55). In 4 it leaned 52 to 59 degrees for half a second: the return starts with a turn of the nose through
180 degrees while the drone speeds up against the wind, and the motors are at their limit then. At 59 degrees that
pack's thrust is just enough to hold the height, so this is the edge: above its rated wind, expect Dragon-L to lose
height at the start of a return near the end of its Li-ion pack. The simulator takes the thrust limit from the model in `sizing/`, so this
shows what ArduCopter does at that limit, not that the limit is right.

## Setting up a new flight controller

Props off for every step until the last one. You need the Mac, a USB-C cable and a microSD card.

1. **Firmware.** Check that the board reports ArduCopter 4.7.x for target `MicoAir743v2` (QGroundControl shows it on
   connect). If not, flash it with QGroundControl. A board flashed with target `MicoAir743-AIO` has different serial
   port numbers and will not match these files.
2. **Guard script.** Copy `scripts/dragon_guard.lua` to the card as `APM/scripts/dragon_guard.lua`.
3. **Settings.** `pip install pymavlink pyserial`, then

   ```
   python3 tools/load_params.py --connect /dev/tty.usbmodemXXXX --drone s --battery lipo --extra 30_first_flights.parm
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
8. **Cradle.** The servo's data sheets disagree about how far it turns, so measure it. The drone stands level, the
   phone is in the cradle, and the app shows the phone's own tilt.
   1. Command -10 degrees (10 down). The pulse is now 1500 us. Put the arm on the servo so that the cradle points
      10 degrees down.
   2. Command -34 degrees (pulse 1300) and write down the phone's tilt. Command +14 degrees (pulse 1700) and write it
      down again. If the cradle moved down instead of up, set `SERVO5_REVERSED` to 1 and start again.
   3. Subtract the two tilts and divide by 400: that is the servo's degrees per microsecond. Example: 34.5 down and
      13.5 up are 48 degrees apart, 48 / 400 = 0.12.
   4. Near 0.12 (48 degrees apart): leave `SERVO5_MIN` 1000 and `SERVO5_MAX` 2000. Near 0.10 (40 degrees apart): set
      900 and 2100.
   5. Check: command -70, 0 and +50. The phone must show the same angles within about 2 degrees, and the servo must
      not buzz at either end.
   6. Watch the compass heading while the cradle moves: it should not change by more than a few degrees.

   More travel afterwards: only if the servo follows pulses down to 900 without buzzing at the end, lower `SERVO5_MIN`
   and `MNT1_PITCH_MIN` together at the measured scale (at 0.12, 83 us for every 10 degrees), never past 90 down.
   Never raise the upper limit past 55: the cradle touches its own tube at 58.
9. **Stop switch and failsafes on the bench.** Props still off, outdoors, the phone connected. Arm from
   QGroundControl (its system id set to 254): the app starts the motors only for a take-off. With the handset off,
   arming must be refused. With the handset on and "land now" on it must be refused too: that is what keeps the
   motors still while a hand is at the drone. Switch "land now" off and arm: "land now" must change the mode to Land, "motors off" must stop the
   motors. Then arm, quit the app, and watch the mode change to SmartRTL or Land within about 3 s. Pull the card out
   and check that arming is refused.
10. **First flights** with `30_first_flights.parm` loaded: wind below 4 m/s, short grass, nobody nearby. Start
    with a one-metre hover and a landing. When the drone has shown that it flies well, load the settings again
    without `--extra`.

### Tuning without a pilot's remote

The gains in `15_*_tune.parm` are computed from the model and held up in the simulator with half the inertia,
1.4 times the thrust and slower motors. They are a starting point. ArduPilot's automatic tuning normally needs
sticks. It worked in the simulator without them like this. This version of the app has no helper for it; a
later one could do the same steps:

1. Calm air. Take off to 10 m.
2. Send "sticks centred" (`RC_CHANNELS_OVERRIDE`, channels 1 to 4 = 1500) ten times a second from the phone.
3. Change to Loiter, then to AutoTune, and wait for "AutoTune: Success" (about 4 minutes per run).
4. Lower channel 3 to land **while still in AutoTune**; on disarm the new gains are saved.

If the phone drops out, the lost-phone return starts after about 3 s and the old gains stay. The stop switch works
during tuning. Such a helper must leave channels 5 and up alone (65535 in every message), or it would hide the switches.
If its messages stop while the app lives, channel 3 comes from the handset after 3 s: with no stick assigned that is
"hold the height", with a throttle stick assigned it could be "sink fast". That is why the stick lines are deleted.

A simulator cannot show frame vibration or motor noise, which is what tuning is really about. If the first hover
looks nervous or sounds rough, land and ask someone who tunes ArduPilot multirotors.

## Known limits

- **Nobody can take over by hand.** The stop switch can land the drone or stop its motors, not steer it.
- **The flight controller does not notice a stop switch that fails in flight.** Only the app can show it (`DSTOP` 0).
- **GPS loss above the height sensor's range is a drift with the wind** until the ground comes into range.
- **Returns do not look at obstacles.** The obstacle stop acts on the phone's velocity commands only, so with or without
  a scanner a return is protected by three things: it retraces the path already flown (within 0.5 m on Dragon-S and
  about 2 m on Dragon-L where that path winds), it flies at 2 m/s at most, and its nose points along the way. Something
  that moved into that path since is hit, and **a return lands exactly on the home point, whoever stands there**. While
  the phone lives the app asks for room there before it lets the flight controller fly home, and otherwise lands on
  the spot with a warning. With a dead phone nobody asks: the owner keeps the take-off point and the way from it free
  (`docs/flight-test-plan.md`, "Before every flying day").
- **A straight return over ground that was never flown** happens only on a walk in open country (P10) or when the app
  itself asks for RTL. It flies at the present height, at least 5 m, at 2 m/s. All standard failsafes retrace or land.
- **On a walk among obstacles a dead phone means a landing on the spot** (P10), whatever is underneath: water, brush, a
  slope. The app says so before such a session starts.
- **With the first-flights file the flight controller's own stop before an obstacle is softer** (`PSC_NE_JERK` 5):
  from 2 m/s Dragon-S stopped 0.55 m from a wall instead of 1.04 m (link-board flights, measured from the drone's
  centre). Fly the first flights with the free space the test plan asks for.
- **The guard script's motor stop needs a height reading or 10 s of stillness.** In long grass with a dead phone
  the motors run up to 10 s longer.
- **Landing in strong wind can tip the drone over.** The simulator keeps it upright; a real one may not stay so.
- **A landing after a GPS loss can be fast sideways.** From 10 m Dragon-S touched down at 0.1 to 2.8 m/s
  sideways in the simulator, and the spread is not explained. Expect a tip-over in that case.
- **Nothing measures the thrust that is left in flight.** The flight controller reduces the lean only when the
  current limit acts, not when the voltage is the limit. The app goes by the wind it estimates, by the charge and by
  the voltage. A tired or cold pack, thin air or a hot day show up as a low voltage under load, which starts the
  return early, but only then. This matters most on Dragon-L's Li-ion pack, which holds 1.94 times the drone's
  weight near its end and 1.2 times at 0 C (model).

## Not yet checked on hardware

Board target and mounting angle; current-sensor scale; hover current and thrust of the finished Dragon-S; the flow
sensor's axes, units and quality scale; motor RPM telemetry from the ESCs and the noise filter against real vibration;
Li-ion voltage curves (the simulator uses a LiPo curve); compass error next to the 6S wiring; the scanner's range in
sunlight; optical flow over grass, water or at dusk; the stop switch radio, its range and its settings; the cradle
servo's scale; the guard script's memory and time on the real processor.

## Running the checks

```
python3 tools/check_params.py            # names and ranges
python3 tools/script_checksum.py         # script and settings agree
cd tests && python3 test_config_sitl.py  # needs the simulator: see sim/README.md
cd tests && python3 test_config_sitl.py --by-hand   # two timing-sensitive checks per drone, on a quiet machine
```
