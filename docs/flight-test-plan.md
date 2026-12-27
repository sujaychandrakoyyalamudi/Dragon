# Flight-test plan

Everything in this repository was calculated or flown in a simulator. This plan is how to find out, in small
steps, whether the real drones behave the same. Do the stages in order, change one thing at a time, and stop at
the first result that does not match.

**Before any of it:** these are fast-spinning machines built from a design that has not flown. Have someone who
builds and flies ArduPilot multirotors look over the finished drone and be there for stages 2 to 4 (a local
model-flying club is the easy way to find one). Wear eye protection whenever props are on. Keep a fire-safe bag
and a bucket of sand where you charge.

**Before every flying day**, with the battery out:

- Daylight only, between sunrise and sunset, and no rain or fog. The drones carry no lights, and the cameras and
  sensors need light.
- Try every motor screw and propeller nut with the tool. Replace a prop that has a nick or a white stress mark.
- Legs, arms, guard and cradle: no cracks, nothing loose.
- Battery strapped down, the strap's loose end tucked in, the battery lead and the small balance plug tied
  inside the frame where no propeller can reach them.
- Phone in the cradle with the thumbscrew tight and the second hold on.
- Stop switch: handset charged, switched on before the drone, and in your hand for the whole flight.
- **Hands and propellers.** "Land now" is **on** before the battery goes in, and stays on while you put the
  phone in and set the flight up: the flight controller refuses to start the motors while it is on, and the app
  shows that it sees the switch. Step back 3 m (Dragon-S) or 5 m (Dragon-L), switch it off, and only then give
  the start by voice or with both arms. After the landing switch it on again before you walk up, and unplug
  the battery before you touch anything else. Never reach for a drone whose motors turn.
- Nobody within 30 m at take-off and landing, and never fly over people.

**Before every take-off: look up.** The drone does not see above itself. A take-off climbs to 2.5 m (Dragon-S)
or 5 m (Dragon-L) and needs 2 to 3 m to stop a climb, so nothing on the drone can save it from a roof, a wire or
a branch over the take-off spot. Start only where the sky is free to at least 4 m (Dragon-S) or 7 m (Dragon-L)
above the ground, and before any shot that rises, to the height of that shot.

| Stage | Where | Props | Phone on the drone |
|---|---|---|---|
| 0 Parts (optional) | outdoors, on the ground, behind a barrier | one, on a test rig | no |
| 1 Bench | desk | **off** | yes |
| 2 First flights | empty field, short grass, wind under 4 m/s | on | old phone or a 210 g dummy first |
| 3 Tuning | same, calm | on | dummy or phone |
| 4 Returns and limits | same | on | phone |
| 5 Obstacles | field with a cardboard wall | on | phone |
| 6 Tracking and commands | field | on | phone |
| 7 Wind | open hilltop or beach, no people downwind | on | phone |

## Stage 0 (optional): one motor of each type, before buying the rest

This test gives one number: the power a motor needs at hover thrust, which decides the flying time. You can
skip it, because stage 2 reads the same from the first hover. Full throttle is **not** tested here. It is read
from a flight log later, with nobody near.

A propeller that breaks or comes off throws its blades outward, in the plane it spins in. The rig below is meant
to keep that plane, and the motor, away from you.

1. **Outdoors or in an empty garage, on the ground. Not at a desk.**
2. Screw the motor with its own four screws to the top of a wooden post about 25 cm tall, and screw the post to
   a board of about 30 x 30 cm. No clamps, tape or cable ties: they let go.
3. Strap weights to the board until the rig weighs at least 3 kg (Dragon-S) or 4 kg (Dragon-L). That is more
   than three times the motor's full thrust. Stand the rig on a kitchen scale and note the reading. The thrust
   is how much the reading drops.
4. Wire it as in the [build guide](build-guide.md): battery, a watt meter (about $15), speed controller, motor.
   Connect the flight controller to the laptop with a USB cable at least 3 m long.
5. **Prop off:** run the motor test in QGroundControl at 5 % and check that the right motor turns, in the right
   direction. The test stops by itself after a few seconds. That is how you cut the power from a distance.
6. Unplug the battery, fit the prop, and lay the phone on the ground, lower than the propeller, filming the
   scale and the watt meter.
7. Stand a sturdy table on its side, or a sheet of plywood at least 12 mm thick, between the rig and yourself.
   Stay behind it, at least 3 m from the rig, in long trousers, shoes and eye protection. Nobody else nearby,
   nothing loose within 2 m of the rig.
8. Plug the battery in. Raise the test throttle in steps of 5 % until the scale shows the hover thrust in the
   table. **Do not go above 50 %.** Unplug the battery before you go near the prop again.

| | Thrust per motor in a hover | Expected power at that thrust |
|---|---|---|
| Dragon-S (2004, 90 mm prop, without the guard) | 186 g | 44 to 60 W |
| Dragon-L (2807, 7-inch prop) | 338 g | 55 to 74 W |

- **Pass:** power at hover thrust inside the range.
- **If the power is above the range:** put your numbers into `sizing/bench/` and run `sizing/run_sizing.py`
  before buying. Flight time and wind strength scale with it.
- Weigh every part as it arrives and compare with the mass table in `hardware/cad/README.md`.

## Stage 1: bench, props off

1. Steps 1 to 9 of "Setting up a new flight controller" in `ardupilot/README.md`.
2. Weigh the finished drone with phone and each pack. The models expect Dragon-S at 841 g with the LiPo pack
   (844 g with the Li-ion pack) and Dragon-L at 1,350 g with its Li-ion pack. More than 3 % over on Dragon-S,
   or 5 % on Dragon-L: run the sizing again with the real mass before stage 7. Dragon-S has little to spare:
   20 g more is the difference between its Li-ion pack being usable and not.
3. Balance: hang or support the drone at the centre between the four motors with each pack fitted. It must sit
   level within a few degrees. Move the pack until it does and mark the position.
4. Link: app connected for 10 minutes; the longest gap between telemetry messages must stay under 0.3 s.
5. Obstacle sensors. Measure each one by day **and** in dim light (indoors or at dusk), because daylight
   shortens their reach:
   - **Scanner:** hold a sheet of cardboard at the height of its beam 2, 4, 6 and 10 m away, on four sides, in
     shade and in direct sun, and note where the app stops seeing it. Repeat with a broom handle held upright.
     If the cardboard is not seen at 6 m in the sun, stop and find out why before any flight near obstacles:
     by day the scanner is the only sensor that sees to the sides and behind.
   - **Phone depth:** the same in the camera direction, out to 5 m.
   - **Ring pods, if fitted:** cardboard at 0.3, 0.5, 1 and 2 m from each pod. Then the broom handle straight
     out to each side and half-way between each pair of neighbouring pods, where two pods share the view with
     the weakest corner of their fields. Expect what the maker's data sheet says: 0.2 to 0.5 m by day, 0.8 to
     2 m in dim light.

   Put the **smallest** reach you found for each sensor, by day and in dim light, into the app's settings.
   The speed limits near obstacles follow from them.
6. Vibration: run the app's vibration check with the motors at a low test speed (props still off), then repeat
   in stage 2 in a hover.
7. Cradle: full travel with the phone in it, drone standing on its legs: nothing touches the ground or the frame.
   **Compass, Dragon-S:** the phone's magnets hang about 130 mm from the satellite receiver with its compass.
   Outdoors, motors off, phone in: watch the heading in the app while the cradle goes through its whole
   travel, and again with the phone taken out. If the heading moves by more than about 5 degrees, stop here
   and ask someone who knows ArduPilot before the first flight: the flight controller would have to take its
   heading from the satellite receiver's movement instead, which this project has not tried.
8. AirPods: speak the commands from 10, 20 and 30 m with the drone's motors off, and note where recognition ends.
9. Stop switch, props off:
   - handset off: the app refuses to start and says that the stop switch is not heard;
   - handset on: the app shows it as ready. Start the motors in the app's bench session, flip "land now": the
     app reports it. With "land now" on, hold "motors off" for a second: the motors stop and stay off;
   - range: someone watches the app while you walk away with the handset in the open. It must stay "ready"
     to at least 200 m. In flight a silent stop switch changes nothing, so the app is the only place that
     shows it.

## Stage 2: first flights

Load `30_first_flights.parm`. Wind under 4 m/s. Nobody within 30 m. **Dragon-S flies these on its LiPo pack.**

1. **Hop:** switch on "First flights" in the app and choose "First hop" on the page Fly. After a countdown of
   30 s the drone takes off to about 1.2 m, hovers 20 s and lands, with nobody in the picture. It lands at
   once if it drifts more than 3 m. The motors must stop by themselves within a few seconds. The app then
   says the "swing figure" of that hover (stage 3).
2. Read the log (QGroundControl or the app): hover throttle near the model's (Dragon-S 0.28, Dragon-L 0.15),
   hover current near Dragon-S 17 A on a half-used LiPo pack / Dragon-L 13 A, vibration under 30 m/s², no
   oscillation in roll or pitch.
   **Dragon-S: write the hover current down.** At 19 A or more the drone takes over 12 % more power than
   the model says. Its Li-ion pack is then too weak for it: do not buy or fly that pack.
3. **Hold:** 3 m up for 2 minutes. The drone should stay within about a metre without wandering or twitching.
4. **Stop switch:** hover at 1.5 m and flip "land now". The drone must land where it is, and the app must say
   that the stop switch was used. Flip it back after the landing. Try "motors off" only on the ground: in
   the air the drone falls.
5. **Lost phone:** switch on "Test flights" in the app's settings (it switches itself off after every
   flight), hover at 2 m and say "Dragon, play dead", then "Dragon, yes". The app then stops talking to the
   flight controller, as a crashed phone would, but still hears "land". The drone must start to land within
   about 3 s.
6. **Battery:** hover one full pack until the app starts the return. Compare the minutes with the model:
   Dragon-S about 4 min on LiPo and 7 on Li-ion, Dragon-L about 15 on Li-ion. The app starts the return with
   about a third of a LiPo pack or a quarter of a Li-ion pack left in these small flights. Compare the
   charger's mAh with the app's count and correct `BATT_AMP_PERVLT`.
7. **Pack temperature:** hold the pack right after each of these landings. Warm is normal. If you cannot
   keep your hand on it (about 55 C or more), let it cool in the open, away from anything that burns, and
   charge it only when it is cold. The model expects that of Dragon-S's Li-ion pack on a warm day: it turns
   about 23 W into heat in a hover, the LiPo pack about 5 W. A pack that ends its flights that hot is being
   asked for too much. Use it on cooler days only, or not at all. An infrared thermometer gives the number;
   most such cells are specified for use up to 60 C.
8. **Dragon-S's Li-ion pack, if you have one,** only after steps 1 to 7 on LiPo, with the hover current under
   19 A, on a calm day: repeat steps 3, 6 and 7 with it. Its file sets a lean limit of 25 degrees.

- **Stop and ask for help** if the drone tips on take-off (motor order or direction), oscillates, drifts away, or
  the motors do not stop after landing.

## Stage 3: is the tuning good enough?

The settings carry a tuning that was calculated from the drone's mass, size and motors. This version of the app
has no tuning helper, so this stage only checks whether that tuning is good enough.

1. Calm air. Fly stage 2 steps 1 to 3 again and watch and listen: no shaking, no pulsing motor sound, no slow
   rocking.
2. Read the **swing figure** (app: Drone, Readings, "Last hover"). It is how fast the drone tips to and fro
   in a hover, in degrees per second. In a light wind it should stay below 10; in the simulator a good tuning
   gave 0.5 to 5 and a badly wrong one 12 to 450. It is a coarse check from the simulator only: it catches a
   tuning that is far off, not one that is merely mediocre.
3. Open the log in QGroundControl and compare wanted and actual roll and pitch. They should lie on top of each
   other, with no wave that keeps going after a move.
4. Look at the heading while the drone leans to one side and back. The phone hangs low at the front, so a lean
   turns the nose a little. Up to about 1 degree is expected; much more than that shows as a sideways shake in
   the film.
5. **Good:** load the settings without the first-flights file and go on.
6. **Not good:** do not go on. ArduPilot can tune itself in the air (AutoTune, described in
   `ardupilot/README.md`), but it needs someone at the sticks of a radio. Ask a person who flies ArduPilot
   multirotors to do it with you.

## Stage 4: returns and limits

Each of these has been flown in the simulator; here you check that the real drone does the same.

1. Speed in steps: Dragon-S 2 and 4 m/s; Dragon-L 2, 5, 8 and 12 m/s (open-field mode, straight lines).
2. Height in steps: 10, 30, 55 m (Dragon-S) and up to 105 m (Dragon-L).
3. **Lost phone at 20 m distance and 10 m height:** say "Dragon, play dead", then "Dragon, yes" ("Test flights" on). The drone
   must fly back along its own path and land near the take-off point.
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
4. Repeat 1 in bright sun and in deep shade.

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
| Dragon-S | 3, 5 m/s | 3, 5, 7 m/s |
| Dragon-L | 5, 8, 10 m/s | 8, 11, 13 m/s |

- **Stop going higher** when the average lean is more than two-thirds of the limit (23 degrees on Dragon-S
  with the LiPo pack, 17 with the Li-ion pack, 37 on Dragon-L), when the app reports the motors at their limit,
  or when the drone cannot hold its place within 3 m. That wind is the drone's real rating; set it in the app.
- Li-ion packs must be at 15 °C or warmer at take-off.
- **Dragon-S's Li-ion pack only below about 1,000 m,** and with the last part of the pack in mind: in the
  simulator it held 6 m/s of rough air with 20 % left and was blown away in 7.

## What to keep

The flight controller's log of every flight (microSD card), the app's session log, the weather, and one line on
what was tested and what happened. If something surprises you, the logs are how someone else can tell you why.
