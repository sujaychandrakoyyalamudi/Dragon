# Flight-test plan

Everything in this repository was calculated or flown in a simulator. This plan is how to find out, in small
steps, whether the real drones behave the same. Do the stages in order, change one thing at a time, and stop at
the first result that does not match.

**Before any of it:** these are fast-spinning machines built from a design that has not flown. Have someone who
builds and flies ArduPilot multirotors look over the finished drone and be there for stages 2 to 4 (a local
model-flying club is the easy way to find one). Wear eye protection whenever props are on. Keep a fire-safe bag
and a bucket of sand where you charge.

| Stage | Where | Props | Phone on the drone |
|---|---|---|---|
| 0 Parts | desk | one, on a test stand | no |
| 1 Bench | desk | **off** | yes |
| 2 First flights | empty field, short grass, wind under 4 m/s | on | old phone or a 210 g dummy first |
| 3 Tuning | same, calm | on | dummy or phone |
| 4 Returns and limits | same | on | phone |
| 5 Obstacles | field with a cardboard wall | on | phone |
| 6 Tracking and commands | field | on | phone |
| 7 Wind | open hilltop or beach, no people downwind | on | phone |

## Stage 0: one motor of each type, before buying the rest

Clamp one motor with its prop (Dragon-S: inside one ring guard) to a kitchen scale so that it pushes down on it,
power it from the battery through the speed controller, and read thrust, volts and amperes.

| | Thrust per motor in a hover | Expected power at that thrust | Full throttle on the LiPo pack |
|---|---|---|---|
| Dragon-S (2004, 90 mm prop in guard) | 186 g | 44 to 60 W | about 700 g |
| Dragon-L (2807, 7-inch prop) | 338 g | 55 to 74 W | about 1,200 g |

- **Pass:** power at hover thrust inside the range, full-throttle thrust not more than 10 % below the table.
- **If hover power is above the range:** put your numbers into `sizing/bench/` and run `sizing/run_sizing.py`
  before buying. Flight time and wind strength scale with it.
- Weigh every part as it arrives and compare with `hardware/cad/` mass table.

## Stage 1: bench, props off

1. Steps 1 to 9 of "Setting up a new flight controller" in `ardupilot/README.md`.
2. Weigh the finished drone with phone and each pack. Planned: Dragon-S 742 g, Dragon-L 1,350 g (Li-ion).
   More than 5 % over: run the sizing again with the real mass before stage 7.
3. Balance: hang or support the drone at the centre between the four motors with each pack fitted. It must sit
   level within a few degrees. Move the pack until it does and mark the position.
4. Link: app connected for 10 minutes; the longest gap between telemetry messages must stay under 0.3 s.
5. Obstacle sensors: hold a sheet of cardboard 1, 2 and 3 m from each pod, in shade and in direct sun, and note
   where the app stops seeing it. Dragon-L: the same with the LiDAR out to 10 m. Put the measured reach into the
   app's settings; the speed limits near obstacles follow from it.
6. Vibration: run the app's vibration check with the motors at a low test speed (props still off), then repeat
   in stage 2 in a hover.
7. Cradle: full travel with the phone in it, drone standing on its legs: nothing touches the ground or the frame.
8. AirPods: speak the commands from 10, 20 and 30 m with the drone's motors off, and note where recognition ends.

## Stage 2: first flights

Load `30_first_flights.parm`. Wind under 4 m/s. Nobody within 30 m.

1. **Hop:** take off to 1 m, hover 20 s, land. The motors must stop by themselves within a few seconds.
2. Read the log (QGroundControl or the app): hover throttle near the model's (Dragon-S 0.23, Dragon-L 0.14),
   hover current near Dragon-S 14 A / Dragon-L 12 A, vibration under 30 m/s², no oscillation in roll or pitch.
3. **Hold:** 3 m up for 2 minutes. The drone should stay within about a metre without wandering or twitching.
4. **Lost phone:** hover at 2 m and force-quit the app. The drone must start to land within about 3 s.
5. **Battery:** hover one full pack until the app starts the return. Compare the minutes with the model
   (hover to empty: Dragon-S 9.9 min, Dragon-L 17.6 min on Li-ion; the return starts at 25 % left). Compare the
   charger's mAh with the app's count and correct `BATT_AMP_PERVLT`.

- **Stop and ask for help** if the drone tips on take-off (motor order or direction), oscillates, drifts away, or
  the motors do not stop after landing.

## Stage 3: tuning

Calm air. Use the app's tuning helper (or the steps in `ardupilot/README.md`), one axis per pack if needed.
Fly stage 2 steps 1 to 3 again afterwards. Then load the settings without the first-flights file.

## Stage 4: returns and limits

Each of these has been flown in the simulator; here you check that the real drone does the same.

1. Speed in steps: Dragon-S 2 and 4 m/s; Dragon-L 2, 5, 8 and 12 m/s (open-field mode, straight lines).
2. Height in steps: 10, 30, 55 m (Dragon-S) and up to 105 m (Dragon-L).
3. **Lost phone at 20 m distance and 10 m height:** force-quit the app. The drone must fly back along its own
   path and land near the take-off point.
4. **Fence:** command a move past the distance limit. The drone must turn back by itself.
5. **Low battery away from home:** let the return start by itself at 25 % and time it.
6. **GPS:** take off beside a building where the app shows weak GPS and check that it limits the height.

## Stage 5: obstacles

A wall of cardboard boxes, 2 m wide and 2 m tall, in the open. Careful mode.

1. Approach at 0.5 m/s, then 1 m/s, then the mode's limit in sun (Dragon-S 1.3 m/s; Dragon-L 2.8 m/s with
   LiDAR). Measure where it stops with a tape laid on the ground: no closer than 1.3 m (Dragon-S) or 2.3 m
   (Dragon-L) from its centre. If it stops closer than 1.0 m or 2.0 m, the flight controller's own stop had to
   act: do not use careful mode until the planner's reaction time has been raised and this test repeated.
2. Fly sideways and backwards at the wall the same way.
3. Put the wall between you and the drone and say "come back". It must go round or retrace, not through.
4. Repeat 1 in bright sun and at dusk.

## Stage 6: tracking and commands

1. Follow at a walk, then a jog, in the open. The person stays in frame; distance stays inside the set range.
2. Each shot once: lead, side, orbit, dronie, rocket, helix, tripod, top-down.
3. Walk behind the cardboard wall. The drone must stop, search, then follow your path or return.
4. Voice, AirPods press and each gesture, at 5, 15 and 30 m.
5. A saved flight plan from start to landing.

## Stage 7: wind

Raise the wind in steps over several days, measured with a hand-held wind meter at head height and by the app's
own estimate. At each step: hover 2 minutes at 10 m, fly a square, **land in that wind and check that the motors
stop**.

| | Li-ion pack | LiPo pack |
|---|---|---|
| Dragon-S | 3, 5, 7 m/s | 5, 8 m/s |
| Dragon-L | 5, 8, 11 m/s | 8, 12, 15 m/s |

- **Stop going higher** when the average lean is more than two-thirds of the limit (27 degrees on Dragon-S,
  37 on Dragon-L), when the app reports the motors at their limit, or when the drone cannot hold its place within 3 m.
  That wind is the drone's real rating; set it in the app.
- Li-ion packs must be at 15 °C or warmer at take-off.

## What to keep

The flight controller's log of every flight (microSD card), the app's session log, the weather, and one line on
what was tested and what happened. If something surprises you, the logs are how someone else can tell you why.
