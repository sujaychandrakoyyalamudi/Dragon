# Flight-test plan

Everything in this repository was calculated or flown in a simulator. This plan is how to find out, in small
steps, whether the real drones behave the same. Do the stages in order, change one thing at a time, and stop at
the first result that does not match.

**Before any of it:** these are fast-spinning machines built from a design that has not flown. Have someone who
builds and flies ArduPilot multirotors look over the finished drone and be there for stages 2 to 4 (a local
model-flying club is the easy way to find one). Wear eye protection whenever props are on. Keep a fire-resistant bag
and a bucket of sand where you charge.

**Before every flying day**, with the battery out:

- Daylight only, between sunrise and sunset, and no rain or fog. The drones carry no lights, and the cameras and
  sensors need light.
- Try every motor screw and propeller nut with the tool. Replace a prop that has a nick or a white stress mark.
- Legs, arms, guard and cradle: no cracks, nothing loose. On Dragon-S the four guards above the propellers are
  screwed down, and none of their thin bars is broken.
- Battery strapped down, the strap's loose end tucked in, the battery lead and the small balance plug tied
  inside the frame where no propeller can reach them.
- Phone in the cradle: the thumbscrew's knob stands on its tube, and the strap round the phone is closed.
- Stop switch: handset charged, switched on before the drone, and in your hand for the whole flight.
- **Hands and propellers.** Put the phone into the cradle while the battery is still unplugged. "Land now" is
  **on** before the battery goes in, and stays on while you set the flight up in the app: the flight
  controller is set to refuse to start the motors while it is on (stage 1 checks that on your drone), and the
  app does not go on before it has seen the switch on. Press *Ready to fly*, step back 4 m (Dragon-S) or 9 m
  (Dragon-L), switch it off there and turn round once on the spot: the app learns how you look from every side,
  and one that knows you only from the front may not know you again from behind. The app starts only when it
  sees all of you at that distance or farther: wait for "I see you", then say "Dragon, take off" and "Dragon, yes", or hold both arms up for a second.
  After the landing switch "land now" on again before you walk up, and unplug the battery before you touch
  anything else. Never reach for a drone whose motors turn.
- Nobody within 30 m at take-off and landing, and never fly over people.
- **Other people.** The drone keeps a circle round everybody its camera has seen (3 m Dragon-S, 7 m
  Dragon-L), but the camera looks at you: whoever is beside, behind or below the drone is unknown to it.
  Nothing on it sees a person below it except one narrow beam. So fly where nobody else is close, and ask
  for less than 2.5 m of height only where nobody else can be. These rules about other people have been
  flown in simulation only. Do not test them with a person: they are a net, not a way to fly among people.
- **The take-off point belongs to the drone for the whole flight.** When the phone fails, the flight
  controller flies the drone back along the way it came and lands it where it took off, without looking for
  people. Do not stand on that spot (stay 3 m from it with Dragon-S and 5 m with Dragon-L) or under the way
  the drone flew from it, leave nothing there, and keep others away. While the phone works, the app asks for
  room there, and lands where it is, with a spoken warning, if it gets none.
  Three kinds of flight differ: during the *First flights* a drone without its phone lands where it is; so
  does one that follows you on a walk among obstacles (*Careful*); on a walk in open country (*Open field*)
  it flies to a place near you, at least 5 m away, and lands there.
- **A landing that nobody asked for comes with a warning:** the reason and "Step aside!" in your ear, then
  three tones and "Step aside!" from the iPhone on the drone. While the app sees somebody right under the
  drone it keeps its height and repeats the warning. Two things cannot be held up by anything: what the
  flight controller does by itself when the battery is low (it flies home and lands on the take-off point;
  on a walk among obstacles it lands where it is), and what it does after the phone has failed.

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
3. Strap weights to the board until the rig weighs at least 3 kg (Dragon-S) or 4 kg (Dragon-L). That is four
   times the small motor's full thrust (0.7 kg) and nearly twice the large one's (2.2 kg), and step 8 stops at
   half throttle. A kitchen scale carries 5 kg. Stand the rig on a kitchen scale and note the reading. The thrust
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
| Dragon-S (2004, 90 mm prop, bare: no ring round it and no guard above it) | 228 g | 53 to 77 W |
| Dragon-L (2807, 7-inch prop) | 350 g | 52 to 70 W |

In the finished Dragon-S the ring round each propeller and the guard above it take more: the model adds 13 %
(`sizing/README.md`). That part is an estimate which this rig cannot check; the first hover's current shows it.

- **Pass:** power at hover thrust inside the range.
- **If the power is above the range:** put your numbers into `sizing/bench/` and run `sizing/run_sizing.py`
  before buying. Flight time and wind strength scale with it.
- Weigh every part as it arrives and compare with the mass table in `hardware/cad/README.md`.

## Stage 1: bench, props off

1. Steps 1 to 9 of "Setting up a new flight controller" in `ardupilot/README.md`.
2. Weigh the finished drone with phone and each pack. The models expect Dragon-S at 912 g and Dragon-L at
   1,400 g with its Li-ion pack and 1,322 g with its LiPo pack. More than 3 % over on Dragon-S, or 5 % on
   Dragon-L: run the sizing again with the real mass before stage 7.
3. Balance: hang or support the drone at the centre between the four motors with each pack fitted. It must sit
   level within a few degrees. Move the pack until it does and mark the position. On Dragon-S the pack only
   slides sideways: if its nose or tail drops by more than a few degrees, find the part that is heavier than
   planned.
4. Link: app connected for 10 minutes; the longest gap between telemetry messages must stay under 0.3 s.
5. Obstacle sensors. Measure each one by day **and** in dim light (indoors or at dusk), because daylight
   shortens their reach:
   - **Scanner:** hold a sheet of cardboard at the height of its beam 2, 4, 6 and 10 m away, on four sides, in
     shade and in direct sun, and note where the app stops seeing it. Repeat with a broom handle held upright.
     If the cardboard is not seen at 6 m in the sun, stop and find out why before any flight near obstacles:
     by day the scanner is the only sensor that sees to the sides and behind.
   - **Phone depth:** the same in the camera direction, out to 5 m. The planner reckons with 4 m.
   - **Ring pods, if fitted:** cardboard at 0.3, 0.5, 1 and 2 m from each pod. Then the broom handle straight
     out to each side and half-way between each pair of neighbouring pods, where two pods share the view with
     the weakest corner of their fields. Expect what the maker's data sheet says: 0.2 to 0.5 m by day, 0.8 to
     2 m in dim light.

   Put the **smallest** reach you found for each sensor, by day and in dim light, into the app's settings.
   The speed limits near obstacles follow from them.
6. Motors: on the app's page Drone, *Motors* turns one motor for two seconds per button (props still off). The
   right motor must turn, in the direction the button says. The page also shows how much the phone shakes. It
   has no pass mark: compare the four motors with each other. The vibration that counts is in the log of the
   first hover (stage 2, step 2).
7. Cradle: full travel with the phone in it, drone standing on its legs: nothing touches the ground or the frame.
   **Compass, Dragon-S:** the phone's magnets hang about 130 mm from the satellite receiver with its compass.
   Outdoors, motors off, phone in: watch the heading in the app while the cradle goes through its whole
   travel, and again with the phone taken out. If the heading moves by more than about 5 degrees, stop here
   and ask someone who knows ArduPilot before the first flight: the flight controller would have to take its
   heading from the satellite receiver's movement instead, which this project has not tried.
8. AirPods: speak the commands from 10, 20 and 30 m with the drone's motors off, and note where recognition ends.
9. Stop switch, props off:
   - handset off: after five seconds the app's page Drone shows the stop switch as *not heard*, and the app
     refuses to start;
   - handset on: the page shows *ready*, and *"land now"* and *"motors off"* while those switches are on. On
     the page Fly the checklist's line *Stop switch* turns green only when the app has seen "land now" on.
     Press *Ready to fly*, switch "land now" off and touch the screen: the app must begin again and ask for
     the switch;
   - on running motors: step 9 of the flight-controller set-up (`ardupilot/README.md`), outdoors. Arm from
     QGroundControl on the Mac, because the app starts the motors only for a take-off. With "land now" on,
     arming must be refused. With it off the motors start; "land now" must then change
     the mode to Land. "Motors off", held for a second, must stop the motors, and they must stay off;
   - range: someone watches the app while you walk away with the handset in the open. It must stay "ready"
     to at least 200 m. In flight a silent stop switch changes nothing, so the app is the only place that
     shows it.
10. How much the position wanders: outdoors under an open sky, drone on the ground, battery in, "land now" on.
    Leave it alone for eleven minutes, then read the app's page *Drone, Readings*, section *Position*: the
    line *Most in one minute of ten*. Nothing moved, so that number is the satellite position wandering. Write
    it down. The gaps that the drone keeps to walls and trees were simulated with about 1.5 m per minute in
    each direction, which is an assumption and not a measurement. If yours is clearly more, the drone will
    come closer to obstacles than the simulations say: fly the obstacle stage (5) with more room, and give
    the number to whoever looks after the tracking software.

## Stage 2: first flights

Load `30_first_flights.parm`. Wind under 4 m/s. Nobody within 30 m.

1. **Hop:** before you plug in the battery, press *Try the count's sound* on the page Fly and turn the
   iPhone up until you would hear it at 30 m. Switch on *First flights* in the app and choose *First hop* on
   the page Fly. With "land now" on, press *Ready to fly*, go 30 m away with the handset in your hand, and
   switch "land now" off there. The iPhone counts ten seconds aloud, with a loud tone for each. Then the drone
   climbs to about 1.2 m, hovers for 20 s and lands. "Land now" stops the count and the flight at any time.
   The drone lands at once if it drifts more than 3 m. The motors must stop by themselves within a few
   seconds. The app then says the "swing figure" of that hover (stage 3).
   This is the only flight that starts without the app seeing you. Every other flight, the rest of the first
   flights included, starts as "Hands and propellers" above says.
2. Read the log (QGroundControl or the app): hover throttle near the model's (Dragon-S 0.32, Dragon-L 0.16),
   hover current near Dragon-S 20 A on a half-used pack / Dragon-L 14 A (12 A on its LiPo pack), vibration
   under 30 m/s², no oscillation in roll or pitch.
   **Write the hover current down.** At 23 A or more on Dragon-S (15.5 A on Dragon-L's Li-ion pack, 13.5 A on
   its LiPo pack) the drone takes over 12 % more power than the model says: expect shorter flights and less
   wind than the documents state, and run the sizing again with the measured power before stage 7.
3. **Hold:** 3 m up for 2 minutes. The drone should stay within about a metre without wandering or twitching.
4. **Stop switch:** hover at 1.5 m and flip "land now". The drone must land where it is, and the app must say
   that the stop switch was used. Leave the switch on until you have unplugged the battery. Try "motors off"
   only on the ground: in the air the drone falls.
5. **Lost phone:** switch on "Test flights" in the app's settings (it switches itself off after every
   flight), hover at 2 m and say "Dragon, play dead", then "Dragon, yes". The app then stops talking to the
   flight controller, as a crashed phone would, but still hears "land". The drone must start to land within
   about 3 s. Stand well beside it: this landing does not look for anybody.
6. **Battery:** hover one full pack until the app starts the return. Compare the minutes with the model:
   Dragon-S about 3 minutes, Dragon-L about 15 on its Li-ion pack. The app starts the return with
   a good third of a LiPo pack or a quarter of a Li-ion pack left in these small flights. Compare the
   charger's mAh with the app's count and correct `BATT_AMP_PERVLT`.
7. **Pack temperature:** hold the pack right after each of these landings. Warm is normal. If you cannot
   keep your hand on it (about 55 C or more), let it cool in the open, away from anything that burns, and
   charge it only when it is cold. The model expects Dragon-L's Li-ion pack to turn about 17 W into heat in
   a hover and the LiPo packs 4 to 7 W. A pack that ends its flights that hot is being asked for too much:
   use it on cooler days only, or not at all. An infrared thermometer gives the number; most such cells are
   specified for use up to 60 C.
8. **Motor temperature (Dragon-S above all):** right after the 2-minute hold, and again after the battery
   hover, unplug the pack and read each motor with an infrared thermometer (about $15). Do not touch them:
   they can be hot enough to burn. Dragon-S's small motors work hard under their guards; the model's estimate
   is 50 to 75 C above the air in a hover, and nobody has measured it. Four motors within 10 C of each other
   are what to expect; one that is much hotter has a fault. If a motor reads above 80 C, let the drone cool
   for ten minutes between flights and do not go on to the wind stage; above 100 C stop flying and ask for
   help. Magnets and windings of small motors are usually made for 80 to 120 C, and neither motor's maker
   states a figure.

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
3. **Lost phone at 20 m distance and 10 m height:** stand at least 5 m from the take-off point and not under
   the way the drone flew, then say "Dragon, play dead", then "Dragon, yes" ("Test flights" on). The drone
   must fly back along its own path and land near the take-off point. It does not look for people on the
   way or at the landing.
4. **Fence:** command a move past the distance limit. The drone must turn back by itself.
5. **Low battery away from home:** let the return start by itself and time it. The level depends on the
   flight and the pack: for the flight the app starts with, a good third of the pack is left on Dragon-S,
   a quarter on Dragon-L's Li-ion pack and four tenths on its LiPo pack, and the app turns back about half a
   minute before that.
6. **GPS:** take off beside a building where the app shows weak GPS and check that it limits the height.

## Stage 5: obstacles

A wall of cardboard boxes, 2 m wide and 2 m tall, in the open. Careful mode, with the 1x lens: the 0.5x lens
gives the app no depth, and in wind the simulated drone then stood still for up to 25 s at a time and lost
the person it followed.

1. Approach at 0.5 m/s, then 1 m/s, then the speed the mode flies in sun (Dragon-S 2.6 m/s; Dragon-L
   2.2 m/s, with the camera looking at the wall). Measure where it stops with a tape laid on the ground: no closer than 1.3 m (Dragon-S) or 2.3 m
   (Dragon-L) from its centre. If it stops closer than 1.0 m or 2.0 m, the flight controller's own stop had to
   act: do not use careful mode until the planner's reaction time has been raised and this test repeated.
2. Fly sideways and backwards at the wall the same way.
3. Put the wall between you and the drone and say "come back". It must go round or retrace, not through.
4. Repeat 1 in bright sun and in deep shade.

## Stage 6: tracking and commands

Before the first flight in which the drone follows you, do the "looks like you" test of the app's guide
(`ios/README.md`, section 2, step 10) in the clothes and the light of that day, with one or two other people
walking through the picture. The app must score you above 40 % (better 60 %) every time you come back into the
picture and the others below 40 %. If it does not, let the drone only hover and film ("Stay there"): a
drone that takes somebody else for you does not know where you are. Nobody has measured these scores with
real pictures yet. The comparison goes mostly by clothes: among people dressed like you use "Stay there" as
well, and after you were out of the drone's sight, look whether it has really found you.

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
| Dragon-S | none | 3, 5, 7 m/s |
| Dragon-L | 5, 8, 10 m/s | 8, 11, 13 m/s |

- **Stop going higher** when the average lean is more than two-thirds of the limit (23 degrees on Dragon-S,
  37 on Dragon-L), when the app reports the motors at their limit, or when the drone cannot hold its place
  within 3 m. That wind is the drone's real rating; set it in the app.
- Dragon-L's Li-ion pack must be at 15 °C or warmer at take-off.

## What to keep

The flight controller's log of every flight (microSD card), the app's session log, the weather, and one line on
what was tested and what happened. If something surprises you, the logs are how someone else can tell you why.
