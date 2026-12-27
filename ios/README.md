# The Dragon app

The iPhone hangs under the drone. The app films you with it and flies the drone so that you stay in the picture. You steer
by voice through AirPods, with your arms, and on the screen before take-off and after landing. In flight it needs no
internet and no computer.

**Nothing in this app has flown a real drone yet, and it has never run on a real iPhone.** Section 7 says exactly what has
been checked and what has not. Read it before the first flight.

1. [Put the app on the iPhone](#1-put-the-app-on-the-iphone)
2. [The first time, in this order](#2-the-first-time-in-this-order)
3. [Every flight](#3-every-flight)
4. [What you can say and show](#4-what-you-can-say-and-show)
5. [What it refuses, and what it does by itself](#5-what-it-refuses-and-what-it-does-by-itself)
6. [Rehearse on the Mac, without a drone](#6-rehearse-on-the-mac-without-a-drone)
7. [What has been checked, and what has not](#7-what-has-been-checked-and-what-has-not)
8. [For whoever changes the code](#8-for-whoever-changes-the-code)

## 1. Put the app on the iPhone

You need a Mac with Xcode 26 or newer (free, App Store), an iPhone 15, 16 or 17 Pro with iOS 17 or newer, its USB-C cable,
and an Apple ID. The free one will do.

1. Download the **whole** repository, not only this folder: the app compiles parts of `core/` too.
2. Double-click `ios/Dragon.xcodeproj`. Nothing else has to be installed or downloaded.
3. In Xcode: **Settings, Accounts, +**, and sign in with your Apple ID.
4. Click the blue **Dragon** at the top of the left column, then the target **Dragon**, then **Signing & Capabilities**.
   - **Team:** choose your name.
   - **Bundle Identifier:** change `org.dragon.app` to something nobody else uses, for example by adding a few letters of
     your own at its end. Apple gives each name to one person only.
5. Connect the iPhone and choose it in the bar at the top of the window. On the iPhone, switch on **Settings, Privacy &
   Security, Developer Mode**. The entry appears once the phone has been connected to Xcode; the phone restarts.
6. Press the triangle (**Run**). The first time takes some minutes.
7. If the iPhone refuses to open the app: **Settings, General, VPN & Device Management**, tap your Apple ID, **Trust**.
8. The app asks for camera, microphone, speech recognition, Bluetooth, location and the photo library. Allow all of them:
   without camera and Bluetooth it cannot fly, without microphone and speech recognition it cannot hear you.
9. If it says that English speech recognition is missing: **Settings, General, Keyboard, Dictation** on, with English,
   and wait for the download. Recognition runs on the phone; no sound leaves it.

An app installed with a free Apple ID **stops opening after seven days**. Connect the phone and press Run again; plans,
films and settings stay. Do this on the last evening before a trip.

For flights, open the app from the home screen, not from Xcode.

## 2. The first time, in this order

**Propellers stay off until step 12.** Tick each step off before you go on to the next one.

- [ ] **1. The two boards.** Flight controller: firmware, and the guard script on its memory card as
  `APM/scripts/dragon_guard.lua` ([ardupilot/README.md](../ardupilot/README.md), steps 1 and 2). Link board: firmware,
  airframe, and its six digits on a label ([firmware/link/README.md](../firmware/link/README.md), section 2).
- [ ] **2. Tell the app what it flies.** Tab **Settings**: drone, battery, your height. Leave **First flights** on and
  **Obstacles** on *Careful*.
- [ ] **3. Pair.** Plug in the drone's battery. Hold the link board's pair button for two seconds, until its blue light
  blinks fast. Open the tab **Drone**. When the iPhone asks, enter the six digits. The line at the top changes to
  *Connected*. From now on the app finds the drone by itself.
- [ ] **4. Write the settings.** **Drone, Set up flight controller, Write the settings.** The app writes everything,
  restarts the flight controller and reads it all back. It must end with *Done … all are verified*. (This does the same as
  step 3 of ardupilot/README.md.)
- [ ] **5. Calibrate** the accelerometer and the compass with QGroundControl on the Mac, and check the horizon
  (ardupilot/README.md, steps 4 and 5). First set QGroundControl's own MAVLink system id to **254**. It normally uses 255,
  which is the phone's number, and would then hide a dead phone from the flight controller.
- [ ] **6. Motors.** **Drone, Motors.** Each button turns one motor for two seconds. The right motor must turn, in the
  direction that the button says. A drone with one wrong motor flips over at take-off.
- [ ] **7. Obstacle sensors.** **Drone, Link board and obstacle sensors.** All ring sensors must work. Press **Set up for
  Dragon-S** (or L). Hang the drone up with a metre of free space around it, press **Learn what the sensors see of the
  drone**, then **Store the board's settings**. With the scanning LiDAR: choose where its front points, press *Fitted*, and
  walk once round the drone. *Nearest obstacle* must follow you: 0° at the nose, 90° on its right.
- [ ] **8. Height and flow sensor** (ardupilot/README.md, step 7). **Drone, Readings** shows the height above the ground;
  compare it with a ruler. Compare the voltage with a multimeter, too.
- [ ] **9. Cradle.** Phone in the cradle, landscape, either way up. **Drone, Phone cradle:** move the slider. Both angles
  must agree within three degrees, and the camera must stay level when you tilt the drone. If not: ardupilot/README.md, step 8.
- [ ] **10. Voice, arms, picture.** AirPods in. Say “Dragon, status”; the app answers. Tab **Fly**: stand in front of the
  drone and tap the frame round yourself. One arm up takes a photo. Both arms up makes the app say what is still missing;
  once nothing is missing, the same sign starts the motors.
- [ ] **11. Outdoors, propellers still off.** Tab **Fly, Checklist:** every line has to be green or a blue note. Then do the
  failsafe test of ardupilot/README.md, step 9: start, quit the app, and watch the flight controller take over.
- [ ] **12. Fly**, as [docs/flight-test-plan.md](../docs/flight-test-plan.md) says from stage 2 on. The first flight is **First
  hop**, on the page *Fly*: 30 seconds after you press Start the drone climbs to about one metre, stays there for 20 seconds,
  and lands. Nobody stands nearer than 30 m, you neither. Afterwards it tells you its **swing figure** (also under *Drone,
  Readings*). In a light wind it has to stay below 10. More means that the drone twitches or swings because its tuning does
  not suit it: do not fly on before somebody who knows ArduPilot has looked at it.
- [ ] **13. A dead phone, in the air** (stages 2 and 4 of the test plan). Nobody can reach the phone up there, so the app plays it:
  switch on **Settings, Test flights**, take off, and say “Dragon, play dead”, then “Dragon, yes”. The app stops talking to
  the flight controller. Within about three seconds the drone has to fly back by itself, and the app says whether it does.
- [ ] **14.** Switch **First flights** off only after that, and write the settings again (step 4): they are part of the flight
  controller's settings.

**First flights** means: no faster than 2 m/s, no higher than 8 m, no farther than 23 m from the start.

## 3. Every flight

1. Follow the list for every flying day at the top of [docs/flight-test-plan.md](../docs/flight-test-plan.md). A Li-ion pack
   comes warm out of an inside pocket. Every flight starts with a **full** pack, because the flight controller counts the
   used charge from there.
2. On the iPhone: at least 30 % battery (better 60), 4 GB free, Low Power Mode off, a Focus on that lets no calls through,
   Bluetooth on.
3. Phone in the cradle, second hold on, drone on level ground under open sky. Plug in the battery and step back.
4. Tab **Fly**: wait for the checklist, confirm that the Remote ID module is on, tap yourself, choose what to fly first, and
   press **Start**. You have ten seconds to walk into the picture. The drone tells you if you stand too near or too far.
   It then climbs to 2.5 m (Dragon-S) or 5 m (Dragon-L), measures its battery pack, and begins.
5. In the air the screen is dark. **Do not lock the phone:** the camera would stop, and the drone would fly back by itself. A
   call would take the microphone away; use your arms then.
6. Films and photos are in the tab **Library**. The drone leans while it flies, and the horizon with it. **Make a copy with a
   level horizon** turns it back; the copy is cropped a little. **Copy to the photo library** puts it among your photos. All
   files, also the flight logs, are in the iPhone's *Files* app under *On My iPhone, Dragon*.

**Plans** are put together at home, in the tab **Plans**: shots with their times, paths drawn on the map, waiting, coming
back. The app says what it cannot fly and why.

## 4. What you can say and show

Say **“Dragon”** first and the command within six seconds. The drone answers each one. “Stop, Dragon!” works, too. A
sentence with “don't” is never obeyed. The app understands English.

| Say “Dragon, …” | Or with your arms | What it does |
|---|---|---|
| take off, then: Dragon, yes | both arms up (Y) for a good second | takes off and begins with what is chosen on the page *Fly* |
| **stop** (also hold, freeze, wait) | both arms straight out to the sides (T) | hovers until you say something else |
| **land** | both arms crossed above the head (X) | lands where it is, at once |
| **come back** (also come home) | both arms up (Y), in flight | flies to you and lands a few metres beside you (setting: *Land after coming back*) |
| photo; burst; panorama | one arm straight up for a second: photo after “3, 2, 1” | takes pictures; for a panorama it turns round once |
| start video; stop video | | |
| follow me; lead me | | behind you; ahead of you, flying backwards |
| side left; side right | | beside you, on your left or right |
| orbit left; orbit right (also circle) | | flies round you until you say something else |
| dronie; rocket; helix | | away and up; straight up; round, away and up. Then it waits there |
| from above | | close and high, looking down |
| stay there; look at me | | stays in place, the camera follows you |
| keep this distance | | same side, distance and height as now, and comes along |
| closer, farther, higher, lower, also “… by three metres” | | |
| distance eight metres; height five metres | | |
| slower; faster | | in a circle |
| show time | | dronie, once round, follow, rocket, come back |
| fly plan *name*; next; continue | | a saved plan; its next step; go on after a “stop” |
| status | | battery, distance, wind |
| play dead; then: Dragon, yes | | only with *Settings, Test flights*: the app falls silent as if the phone had died, and says whether the flight controller brings the drone back. “Land” and “come back” still work |

Only the arms of the person who is being filmed count. Take the arms down before you give the same sign again.
*Settings, AirPods stem* adds one press for stop and two for come back. That is a trial.

**There is no command that stops the motors in the air:** the drone would fall. “Land” is the fastest way down.

## 5. What it refuses, and what it does by itself

It does not start:

| When | Because |
|---|---|
| a check of the flight controller fails, its guard script is silent, or a safety setting differs | these bring the drone back when the phone fails |
| the position is not good, fewer than 8 satellites | it would drift. *Settings, Fly without satellites* allows it, low and slow |
| the pack is not full (below about 87 %) | the low-battery return counts from a full pack |
| the link board says that this is the other drone, or its sensors do not report | the limits would be wrong |
| *Careful* is chosen on Dragon-L without the scanning LiDAR | the small sensors do not reach far enough for its size |
| something is above it | it climbs before it looks round. The sensor sees only 2 to 4 m up; look yourself |
| the phone does not hang in landscape, its camera does not run, or the cradle does not nod | it would be blind |
| the phone has less than 30 % or 4 GB, or is hot | it is the pilot |
| Remote ID is not confirmed | the rules in most countries ask for it |
| nobody stands in front of it, or too near | Dragon-S needs you at least 3.5 m away, Dragon-L 8 m |

It only gives a hint about a cold pack, the wind and missing AirPods. Those are yours to judge.

In the air, by itself and with a spoken reason:

| When | It |
|---|---|
| it loses you | looks for you where you should be, then comes to where it last saw you. When it finds you, it goes on filming. If not, the flight controller brings it back |
| the battery runs low | comes back and lands, before the flight controller has to do it |
| its own path has become so long that the flight controller could not fly it back alone before the battery is empty | comes back and lands (more below) |
| the wind is stronger than the pack can stand: mean / gust Dragon-S 7 / 10 m/s Li-ion, 8 / 12 LiPo; Dragon-L 11 / 15 Li-ion, 15 / 20 LiPo | comes back and lands. The drone's own speed against the wind counts |
| the pack turns out cold or worn right after take-off | lands, or accepts only half the wind |
| the phone gets hot, drops to 15 %, or shakes too much; the cradle jams; the connection stutters | comes back and lands. At 5 % it lands at once |
| the camera, the obstacle sensors (in *Careful*) or the flight controller fall silent | lets the flight controller return along the path it came |
| the app crashes or the phone dies | the flight controller notices within three seconds and returns by itself |
| the satellites are lost | goes below 4 m (Dragon-S) or 9 m (Dragon-L) and stays there, or lands if it does not know its position |
| your AirPods are gone and you are farther than 15 m (Dragon-S) or 40 m (Dragon-L; setting) | comes nearer |
| something else has taken over, and for a minute nobody says anything | flies back |

**Careful** and **open field.** In *Careful* the drone flies no faster than its sensors can see: Dragon-S with its small
sensors about 1.3 m/s in sunshine and 2 m/s in shade, so it follows a walk and not a jog; with a scanning LiDAR about
3.3 m/s. Dragon-L 2.8 to 4.9 m/s. It says “I am limited by what I can see” when you walk away from it. No sensor here sees
wires, thin branches or glass. In *Open field* you promise that nothing is in the way; the drone then does not slow down.

**When the phone fails** (setting): *Back the way it came* follows its own path to the take-off point. *Towards me* flies
straight to a place where it has been on this flight, 5 m (Dragon-S) or 9 m (Dragon-L) or more from where it last saw you.
Neither of them looks for obstacles.

**How long a path may get.** The flight controller flies back slowly, because it sees nothing: along its own path it makes about
1.4 m/s. The app adds up that path all the time, without the loops, which the flight controller leaves out. It turns back while
the battery still lasts for the whole way home, the landing and 30 seconds more, and says “The way back along my path is getting
long for this battery”. If you walk over ever new ground, that happens at the earliest after about 150 m with Dragon-S and a
LiPo pack, 360 m with Li-ion, 280 m with Dragon-L and a LiPo pack (half of that in the strongest wind) and 700 m with Li-ion.
With *Towards me* only the straight way counts, so for a long walk in open country choose that. The plan editor warns about
paths that are too long.

**The wind** on the screen is worked out from how far the drone leans. It is right within about 2 m/s and reads low when
the wind comes from the side of the phone, because the drone then leans less.

## 6. Rehearse on the Mac, without a drone

ArduPilot's simulator flies the drone on the Mac, with the drone's real settings. The app plays a person who stands in front
of it and walks round a square. Your voice, the checklist, the screens and all decisions are real; the camera's picture and
the arm signs are not part of it.

Once, in the Terminal, in the repository's folder (about 15 minutes; needs Xcode and
[Python 3.13](https://www.python.org/downloads/)):

```
export ARDUPILOT_DIR=~/ardupilot SIM_VENV=~/venvs/sim
JOBS=8 CC=clang CXX=clang++ sim/setup_ardupilot.sh
```

Each time:

```
export ARDUPILOT_DIR=~/ardupilot
~/venvs/sim/bin/python ios/Tools/rehearse.py --drone s --first-flights
```

It prints an address and a port. In the app: tab **Drone**, *Rehearsal without a drone*, enter both, **Start a rehearsal**. The
iPhone has to be in the same Wi-Fi as the Mac and asks once whether the app may use the local network. The app also runs in
Xcode's iPhone simulator, where the address is `127.0.0.1`. `--wind 6` adds wind. `--first-flights` belongs to the setting of
the same name in the app; leave it out when that is off.

## 7. What has been checked, and what has not

| What | How it was checked |
|---|---|
| Everything the app decides: messages to the flight controller and the link board, settings, flight states with every failsafe, speech commands, arm signs, plans, obstacle points, battery and wind estimates | 196 unit tests, on Linux and on Apple's machines with Xcode 26 and 27 |
| The same code flying ArduCopter 4.7.3 with the drones' real settings, both drones | simulated flights on Linux, results below |
| The part that runs in the app in real time | a simulated flight with each drone in real time, on Linux and on one of Apple's machines, with the commands of section 6: status five times a second, longest gap 0.25 s on Linux and 0.5 s on the busy Mac |
| The app as a whole | built for the iPhone on Apple's machines, with Xcode 26 and 27. Its five tests pass in Apple's iPhone simulator, which has no camera and no Bluetooth: record a film and level it, the direction of the picture, all screens for both drones, status on the screen, the texts that ask for permissions |

**Never checked, because it needs a real iPhone and a real drone.** Go through this list at home and in the field, and do not
trust any of it before you have seen it work:

| What | What to look at |
|---|---|
| Finding people in the picture | tab *Fly*: is there a frame round you at 5, 10, 20, 40 m, in sun, shade and against the light? Among other people? |
| The direction the camera looks | *Drone, Phone cradle*: the measured angle, with the phone in both ways up |
| Arm signs | each one at 5, 10 and 15 m |
| Voice | from 10, 20 and 30 m, in wind, and with the motors running |
| Bluetooth | pairing; ten minutes connected, then *Link board, Longest silence* below 0.3 s; walk 100 m away and come back |
| Heat and battery of the phone | 20 minutes of filming in the sun |
| Films, photos, level horizon, copies in the photo library | film while you tilt the phone, then make the level copy |
| LiDAR distance, the light measurement that chooses “sun” or “shade” | only through the flight log |
| Shaking of the phone under a flying drone, wind on a real airframe, the real sensors in sunlight | the stages of docs/flight-test-plan.md |

**What the simulated camera assumes.** A lens that sees 72° across and 44° up and down. 15 pictures a second, 5 % of them
without the person although they are there. The result comes 60 to 140 ms after the picture. The edges of the frame are off by
1.5 % of the person's height from picture to picture, by another 2 % that drifts slowly, and by a constant 1.5 %. The camera's
angle is off by a constant 0.5° and jitters by 0.15°. One person, never confused with another. If the real camera is worse,
the real flights will be.

**Left out:** automatic tuning without sticks, and free requests in your own words with Apple's language model.

**For a later version:** when its path gets too long, the app could tell the flight controller to fly straight to a point near you
from then on, as it already does with *Towards me*, instead of ending the flight.

The swing figure is the speed, in degrees per second, with which the drone tips to and fro in a hover. In the simulator good
tuning gave 1 to 5 in wind up to 7 m/s, tuning that was much too soft 12 to 27, and much too hard 200 and more. That is where
the mark of 10 comes from; no real drone has confirmed it.

### Results of the simulated flights

How to read the misses in strong wind: the drones then fly farther away from you than asked, on purpose. The core keeps room
for a gust that pushes the drone towards you. You are smaller in the picture, but not cut off. In the strongest gusts
Dragon-L also does not hold the picture as steady as it should.

<!-- results: written by ios/Tools/publish_results.py from ios/TestResults -->

**Whole flights and failures: 56 of 56 passed**, Li-ion packs, 28 sessions with each drone: follow, circle, come back; plan; until the battery is low; first flights; stop and hold; P1 app hangs; P1 velocity commands get lost; P1 phone dies; P1 app starts again in the air; P2 laptop brakes, then lands; P2 nobody gives orders; P6 roof; P7 landing in wind; P8 satellites lost, low; P8 satellites lost, high; P8 start without satellites; P9 moving return point, phone dies; P10 settings left over; P13 no guard script; wrong safety setting; too few satellites; edge of the area; too much wind; person gone; person found again; careful mode in full sunshine; tree in the way; circle cut by a house. (P1 to P13 are the rules in [ardupilot/README.md](../ardupilot/README.md).) Every check: [sitl_sessions.md](TestResults/sitl_sessions.md). Flown on 2026-12-27 with `core` d27e49d, `ios/DragonKit/Sources` d64ed74, `ardupilot/params` 1fb7d27, `ardupilot/scripts` 5fbc43a, `sim` 4327f84.

**Filming in wind: 20 of 28 passed**, LiPo packs. Wind: Dragon-S 8 m/s with gusts to 12, Dragon-L 15 m/s with gusts to 20. The numbers are what 95 % of the pictures stay below: how far the person is from their place in the picture (72° wide), and how far the drone is from its distance. Bold: beyond the mark of 8°, or of 2 m (S) and 3 m (L). The person was out of the picture for 0 seconds in all flights together.

| Shot | Air | S: off its place | S: off its distance | L: off its place | L: off its distance |
| --- | --- | --- | --- | --- | --- |
| following a walk, 1.4 m/s | calm | 4.8° | 0.8 m | 3.1° | 1.8 m |
| following a walk, 1.4 m/s | wind | 5.0° | **5.5 m** | 7.2° | **4.9 m** |
| following a walk, 1.4 m/s | gusts | 5.8° | **5.9 m** | **9.4°** | **8.9 m** |
| following a run, 3.5 m/s | calm | 3.3° | - | 3.7° | - |
| following a run, 3.5 m/s | wind | 4.1° | - | 6.2° | - |
| following a run, 3.5 m/s | gusts | 4.2° | - | **8.6°** | - |
| circle | calm | 1.6° | 0.3 m | 1.1° | 0.3 m |
| circle | wind | 3.2° | 0.7 m | 5.4° | 1.2 m |
| circle | gusts | 5.2° | **3.1 m** | 6.4° | **5.5 m** |
| dronie | calm | 1.4° | - | 2.1° | - |
| dronie | wind | 2.8° | - | 4.9° | - |
| dronie | gusts | 4.3° | - | **10.2°** | - |

- Dragon-S, lost phone, wind: passed; SmartRTL 2.8 s after the phone went silent, 42 m away; 0.48 m from the take-off point.
- Dragon-S, tree, wind: passed; 4.00 m between the drone's middle and the nearest surface (mark 0.35 m).
- Dragon-L, lost phone, wind: passed; SmartRTL 2.5 s after the phone went silent, 82 m away; 0.33 m from the take-off point.
- Dragon-L, tree, wind: passed; 2.83 m between the drone's middle and the nearest surface (mark 0.50 m).

All numbers: [sitl_wind.md](TestResults/sitl_wind.md). Flown on 2026-12-27 with `core` d27e49d, `ios/DragonKit/Sources` d64ed74, `ardupilot/params` 1fb7d27, `ardupilot/scripts` 5fbc43a, `sim` 4327f84.

<!-- end of results -->

## 8. For whoever changes the code

| Folder | What is in it |
|---|---|
| `DragonKit/Sources/DragonKit` | everything that needs no iPhone: flight logic (`Flight/Director*.swift` is the pilot), MAVLink, link board, commands, plans |
| `DragonKit/Sources/DragonSim`, `dragon-sitl` | the simulated person, camera and sensors, and the program that flies them against ArduCopter |
| `Dragon`, `Dragon.xcodeproj` | the app: camera, people finder, voice, Bluetooth, films, screens |
| `DragonTests` | tests of the app |
| `Tools`, `TestResults` | generators, simulated flights, their results |

```
swift test                                                     # in the repository's folder; Linux and Mac
swift build -c release --product dragon-sitl
~/venvs/sim/bin/python ios/Tools/sitl_sessions.py --save       # whole flights and failures, about half an hour
~/venvs/sim/bin/python ios/Tools/sitl_wind_sessions.py --save  # filming in wind
ios/Tools/sync_generated.sh                                    # after changes in ardupilot/params or the link board's header
```

- After a change in `core/include`, delete the folder `.build` first. The Swift package manager does not notice changed C
  headers and builds a program that crashes.
- The version numbers of the core, the settings and the app that were flown stand in `TestResults/*.json`.
- `.github/workflows/ios.yml` runs the tests and builds the app after every push.
