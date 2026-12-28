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

- [ ] **1. The two boards and the stop switch.** Flight controller: firmware, and the guard script on its memory card as
  `APM/scripts/dragon_guard.lua` ([ardupilot/README.md](../ardupilot/README.md), steps 1 and 2). Link board: firmware,
  airframe, and its six digits on a label ([firmware/link/README.md](../firmware/link/README.md), section 2). Stop switch: set up
  the handset and bind it to the receiver (ardupilot/README.md, section *Stop switch*).
- [ ] **2. Tell the app what it flies.** Tab **Settings**: drone, battery (only Dragon-L has a choice), your height. Leave **First
  flights** on.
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
  direction that the button says. A drone with one wrong motor flips over at take-off. The same page shows the **stop switch**:
  *ready* with the handset on, *“land now”* and *“motors off”* while these switches are on, *not heard* five seconds after you
  have switched the handset off. Somebody watches the app while you walk away with the handset: it has to stay *ready* for 200 m.
- [ ] **7. Obstacle sensors.** **Drone, Link board and obstacle sensors.** Press **Set up for Dragon-S** (or L): that tells the
  link board where everything sits, the scanning LiDAR too. Then answer **Does this drone have the ring of small sensors?**
  It is an option. Until you say *not fitted*, a new board looks for the ring and keeps the drone on the ground. Walk once round the
  drone, two metres away: *Nearest obstacle* must follow you, 0° at the nose, 90° on its right. If it is off by a quarter turn, choose
  where the front of the LiDAR points and press *Fitted*. With a ring, all its sensors must work; hang the drone up with a metre of free
  space around it, press **Learn what the sensors see of the drone**, then **Store the board's settings**. At last measure how far
  each sensor sees, by day and in dim light ([docs/flight-test-plan.md](../docs/flight-test-plan.md), stage 1), and put the smallest
  numbers into **Settings, How far the sensors see**. The speed in *Careful* follows from them.
- [ ] **8. Height and flow sensor** (ardupilot/README.md, step 7). **Drone, Readings** shows the height above the ground;
  compare it with a ruler. Compare the voltage with a multimeter, too.
- [ ] **9. Cradle.** Battery out, phone into the cradle, landscape, either way up, then the battery: from now on always in this order.
  Keep your fingers out of the cradle: it moves as soon as it has power. **Drone, Phone cradle** sets an angle and shows what the phone
  measures. Use it to measure the servo as ardupilot/README.md, step 8, says: first -10°, then -34° and 14°. In the end the two
  angles must agree within two degrees at -70°, 0° and 50°, the servo must not buzz there, and the camera must stay level when you
  tilt the drone.
- [ ] **10. Voice, arms, picture.** AirPods in, “land now” on. Say “Dragon, status”; the app answers. Tab **Fly**: stand in front of
  the drone and tap the frame round yourself. One arm up takes a photo. Both arms up makes the app say what is still missing for a
  flight.
  **Does it know you again?** It must find you when you have been out of its sight, and must not go with a stranger. It tells you from
  others by your looks, mostly by your clothes, and nobody has measured yet how well. So test it outdoors, battery in and propellers off,
  with the clothes and the light of a flight, before the drone follows you for the first time. Start the iPhone's screen recording. Tap
  yourself and walk about for a minute, 5 and 10 m away, so that it sees you from all sides. Then leave the picture, once for 2 and once for
  10 seconds, and come back facing it, sideways and backwards. Then let two or three other people walk through the picture without you.
  Afterwards read in the recording the line below the picture, “looks like you, … %”. Whenever you come back it has to be **above 40 %**, better
  above 60 %, and for the others **below 40 %**. If not, take a jacket of one strong colour that nobody else wears there, and test again.
  **As long as you stay below 40 %, or others come above it, do not let the drone follow you.** Take *Stay there* then: the drone hovers, only its
  camera turns with you, and you can take photos. Before every start the app makes a small test of its own and then flies only *Stay there* by
  itself (section 5). But that test sees nobody except you, or whoever happens to stand there: **it cannot replace this one.** *Drone, Readings,
  Looking for people* shows whether the iPhone is fast enough for all this.
- [ ] **11. Outdoors, propellers still off.** “Land now” on, phone into the cradle, then the battery, as for every flight (section 3).
  Tab **Fly, Checklist:** every line has to be green or a blue note. *Stop switch* gets green only when the app has seen “land now” on: that is
  the test of the switch. Press **Ready to fly**, switch “land now” off and touch the screen: the app has to begin again and ask for the
  switch. Then do the tests of ardupilot/README.md, step 9. They show on your drone what until now has only been set: that the motors do
  not start while “land now” is on, that both switches work, and what the flight controller does when you quit the app.
  At last leave the drone alone for eleven minutes, battery in, “land now” on, under an open sky. **Drone, Readings** then shows how
  far the satellite position has wandered although nothing moved. Write down *Most in one minute of ten*: the gaps that the drone keeps
  to walls and trees allow for 1.5 m (stage 1, step 10 of the test plan).
- [ ] **12. Fly**, as [docs/flight-test-plan.md](../docs/flight-test-plan.md) says from stage 2 on. The first flight is **First
  hop**, on the page *Fly*. Before you plug in the battery, press **Try the count's sound** and turn the iPhone up with its volume
  buttons while it beeps. Then everything as in section 3, but after **Ready to fly** you go 30 m away, with the handset in your hand,
  and nobody else is nearer. Switch “land now” off there. The iPhone counts ten seconds aloud, with a tone for each one. Then the drone
  climbs to about one metre, stays there for 20 seconds, and lands. “Land now” is meant to stop the count, and the flight, at any time. **This is
  the only flight that starts without a look at how far away you are**, because the camera may not find you at 30 m. That is why you
  start it with the switch in your hand, and why the app is set to refuse every other flight that way. Afterwards the drone tells you its
  **swing figure** (also under *Drone, Readings*). In a light wind it has to stay below 10. More means that the drone twitches or
  swings because its tuning does not suit it: do not fly on before somebody who knows ArduPilot has looked at it. It also tells you
  what hovering takes, beside the calculated current. Write that down. From the value *Too much* on (table in section 3) the drone as
  you have built it takes more power than planned: expect shorter flights, and fly it only in less wind.
- [ ] **13. The stop switch, in the air** (stage 2 of the test plan). Choose *First hop* once more and flip “land now” while the drone
  hovers. It has to come down where it is, and the app says that the stop switch was used. Leave the switch on until you have
  unplugged the battery. Never try “motors off” in the air: the drone falls.
- [ ] **14. A dead phone, in the air** (stages 2 and 4 of the test plan). Nobody can reach the phone up there, so the app plays it:
  switch on **Settings, Test flights**, take off, and say “Dragon, play dead”, then “Dragon, yes”. The app stops talking to
  the flight controller, and says whether that notices it within about three seconds. During the *First flights* the drone then
  has to land where it is; later, with that setting off, it has to fly back the way it came and land where it started. It looks out for
  nobody then: do not stand below it, and keep away from the place where it started.
- [ ] **15.** Switch **First flights** off only after that. The app writes the few settings that differ into the flight controller by
  itself, before the next take-off; the same goes for another battery pack. From now on **Obstacles** is on *Careful* (section 5).

**First flights** means: the drone is set to fly no faster than 2 m/s, no higher than 8 m, and no farther than 23 m from the start. Fly them
**only over an open, empty place**. The app treats it as an *Open field* and does not slow down for what it cannot see: with the gentle
settings of these flights the drone cannot lean quickly enough to look over the whole height of its way, as *Careful* needs it.

## 3. Every flight

1. Follow the list for every flying day at the top of [docs/flight-test-plan.md](../docs/flight-test-plan.md). Every flight starts with
   a **full** pack, because the flight controller counts the used charge from there. For Dragon-L take the pack that suits the day
   (below), set it in **Settings**, and bring a Li-ion pack warm out of an inside pocket.
2. On the iPhone: at least 30 % battery (better 60), 4 GB free, Low Power Mode off, a Focus on that lets no calls through,
   Bluetooth on.
3. Drone on level ground, at a place that stays free for the whole flight: when something fails the drone is set to come back there by
   itself and to land, whoever stands there. **Look up:** 4 m above Dragon-S and 7 m above Dragon-L must be free, because nothing on the drone sees
   what is above it. If it is to follow you, that counts for the whole way.
4. **Hands and propellers.** The iPhone hangs close to the propellers. So the motors must not be able to start while a hand is there:
   - Switch the handset on, and **“land now” on**. While that switch is on, the flight controller is set to refuse to start the motors,
     whatever the app or anybody else does. Step 11 of section 2 has shown you that yours does refuse.
   - **Phone into the cradle, and its strap closed, while the battery is still unplugged:** your fingers are right under the propellers.
     The screen is meant to stay on there. What needs no drone you can choose now, or before: the pack, the first shot, a plan.
   - **Only then plug in the battery.** Tie its lead down; on Dragon-S put the cap on. Keep your fingers out of the cradle, which moves as
     soon as it has power, and leave the drone still until the checklist comes to life.
   - Tab **Fly**: wait for the checklist. It is set to wait until the drone has reported “land now” as on. Confirm that the Remote ID
     module is on, choose what to fly first, tap yourself if somebody else is in the picture. If it is to follow you, and you wear something
     new or the light is different, repeat the short version of the test in step 10 of section 2: out of the picture and back again. Then
     press **Ready to fly**. No motor is meant to start on that yet.
   - Take the handset and **step back**, 4 m from Dragon-S or 9 m from Dragon-L, so that the camera sees all of you.
   - **Switch “land now” off, and turn round once,** slowly, in about four seconds, with nobody within two steps of you. The app learns what
     you look like from all sides. If it loses sight of you for more than half a second meanwhile, or somebody stands right beside you, it does
     not learn the rest. It still starts, but from a side that it does not know it may take you for a stranger, and in the air it asks you to
     turn towards it. It compares you ten times, which takes about two seconds, and says “I see you”, or what is still wrong, for example that
     you are too near.
   - Say **“Dragon, take off”** and, when it asks back, **“Dragon, yes”**. Or raise **both arms** for a good second.

   It counts to three and climbs to 2.5 m (Dragon-S) or 5 m (Dragon-L), measures its battery pack, and begins. If somebody touches the
   phone after the switch went off, or two minutes pass without a sign, the app is set to begin again with “land now” on.

   **You have changed your mind?** “Dragon, stop”, crossed arms or “land now” are meant to end the start at any moment. Once the motors have
   been told to take off, that is a landing: the drone may still lift off for a moment and climb a metre or two before it comes down. Stay
   away until the app has said that the motors have stopped.
5. In the air the screen is dark. **Do not lock the phone:** the camera would stop, and the drone would fly back by itself. A
   call would take the microphone away; use your arms then. Keep the handset in your hand until the motors stand still.
6. **After the landing:** motors still, **“land now” on**, then go to the drone. **Unplug the battery before you touch anything else.**
   Never reach for a drone whose motors turn.
7. Films and photos are in the tab **Library**. The drone leans while it flies, and the horizon with it. **Make a copy with a
   level horizon** turns it back; the copy is cropped a little. **Copy to the photo library** puts it among your photos. All
   files, also the flight logs, are in the iPhone's *Files* app under *On My iPhone, Dragon*.

**Which pack.** *Dragon-S* flies with its LiPo pack only. For *Dragon-L* the Li-ion pack is the standard, at 15 °C or warmer. Its
LiPo pack is for wind, cold and mountains, and for flights that stay near.

What a full pack is good for. All this is calculated and not measured yet. The minutes count from the take-off until the drone turns
back because of its battery, in still air; in brackets, in the strongest wind that the pack may fly in:

<!-- packs: written by WRITE_README=1 swift test --filter ReadmeTests -->
|  | Wind, mean / gusts | Minutes in the air, close and low | ... with the most room | New path before it turns back | Hovering takes | Too much |
| --- | --- | --- | --- | --- | --- | --- |
| Dragon-S, LiPo 1800 mAh | 7 / 10 m/s | 3.5 (3.2) | 2.4 (2.3) | 130 m (120 m) | 20.3 A | 23 A |
| Dragon-L, Li-ion 4500 mAh | 10 / 14 m/s | 15.9 (13.7) | 12.9 (11.0) | 740 m (630 m) | 13.6 A | 15.5 A |
| Dragon-L, LiPo 2200 mAh | 13 / 17 m/s | 6.7 (4.6) | 3.1 (2.1) | 295 m (185 m) | 11.8 A | 13.5 A |
<!-- end of packs -->

The app itself is set to start back about half a minute earlier, so that the drone should stand on the ground when the flight controller
would take over. The drone's own speed counts as wind, too: following you at a walk against the wind adds 1.4 m/s. What hovering really
takes the app measures after every take-off. It says it after the *First hop*, later only if it is *too much*, and *Drone, Readings* shows
it. A drone that takes that much has less time in the air than the table says, and should fly only in less wind.

**How far it may go.** *Close and low* is how the app starts: a flight is set to stay within 30 m of the start and below 15 m with
Dragon-S, within 60 m and below 40 m with Dragon-L. *Settings, How far it may go* allows up to 58 m and 55 m with Dragon-S, 148 m and 105 m
with Dragon-L, and shows what that costs: the flight controller flies home slowly and perhaps against the wind, so from farther away
it has to keep more of the battery for that. With Dragon-L's LiPo pack that is most of it.

**On a hike** switch on *Settings, I walk on: follow me away from the start*. The drone then goes along as far as you walk. That
changes what it does when the phone fails; read that in section 5 first.

**Plans** are put together at home, in the tab **Plans**: shots with their times, paths drawn on the map, waiting, coming
back. The app says what it cannot fly and why, and is set to refuse a plan that its flight core refuses. Whatever height you draw, the
drone is set to stay below 8 m (Dragon-S) or 60 m (Dragon-L) above you or the ground, whichever is higher, and is set not to fly lower than
1 m or 2 m above the ground. The plan editor says which height it is going to fly.

## 4. What you can say and show

Say **“Dragon”** first and the command within six seconds. The drone answers each one. “Stop, Dragon!” works, too. The
app is set to ignore a sentence with “don't”. It understands English.

| Say “Dragon, …” | Or with your arms | What it is meant to do |
|---|---|---|
| take off, then: Dragon, yes | both arms up (Y) for a good second | takes off and begins with what is chosen on the page *Fly*. Only after *Ready to fly*, with “land now” off, and with you far enough away |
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
| closer, farther, higher, lower, also “… by three metres” | | lower than 2.5 m above your feet only when the camera has seen nobody else for 30 seconds (section 5) |
| distance eight metres; height five metres | | the same |
| **ceiling six metres** | | in *Careful*: you have looked up, and the sky is free up to 6 m above you. The drone stays 1 m below that, until the landing (section 5) |
| slower; faster | | in a circle |
| show time | | dronie, once round, follow, rocket, come back |
| fly plan *name*; next; continue | | a saved plan; its next step; go on after a “stop” |
| status | | battery, distance, wind |
| play dead; then: Dragon, yes | | only with *Settings, Test flights*: the app falls silent as if the phone had died, and says whether the flight controller brings the drone back. “Land” and “come back” still work |

Only the arms of the person who is being filmed count. Take the arms down before you give the same sign again.
*Settings, AirPods stem* adds one press for stop and two for come back. That is a trial.

**There is no command that stops the motors in the air:** the drone would fall. “Land” is the fastest way down. The **stop switch**
in your hand is meant to work also when the app or the phone does not. Its “land now” does the same as the command. Its “motors off” drops the
drone; that is for the moment in which it would otherwise hurt somebody.

## 5. What it refuses, and what it does by itself

This section says what the app **is set to do**. All of it has been tried in the simulator only (section 7), and it rests on sensors that see
little and on a camera that may miss somebody. So keep your distance, and keep the switch in your hand.

It is set not to start:

| When | Because |
|---|---|
| a check of the flight controller fails, its guard script is silent, or a safety setting differs | these bring the drone back when the phone fails |
| the stop switch is not heard, or “motors off” is on | when the phone fails, nothing else stops the drone |
| “land now” has not been on and off again since the last touch on the screen | the hand that touches the phone is at the propellers |
| the position is not good, fewer than 8 satellites | it would drift. *Settings, Fly without satellites* allows it, low and slow |
| the pack is not full (below about 87 %) | the low-battery return counts from a full pack |
| the link board says that this is the other drone, or a sensor that is fitted does not report | the limits would be wrong |
| *Careful* or *I walk on* is chosen without the scanning LiDAR | by day the drone could not see to its sides or behind. *Open field* near the start stays possible |
| a ring sensor sees something above it | it climbs before it looks round. Without the ring, and by day also with it, nothing sees above the drone: that is your job |
| the phone does not hang in landscape, its camera does not run, or the cradle does not nod | it would be blind |
| the phone has less than 30 % or 4 GB, or is hot | it is the pilot |
| Remote ID is not confirmed | the rules in most countries ask for it |
| it does not see all of you, or you are nearer than 3.5 m (Dragon-S) or 8 m (Dragon-L) | somebody may be at the propellers. Only the *First hop* starts without this |
| it is still comparing you with what it has learned of you | only by that can it tell you from other people later. If that does not work within ten seconds it starts all the same, but only to stay in one place (more below) |

It only gives a hint about a cold pack, the wind and missing AirPods. Those are yours to judge.

In the air it is set to do this by itself, and to say why:

| When | It |
|---|---|
| it loses you | looks for you where you should be, then comes to where it last saw you, and asks you to turn towards it. It tells you from others by your looks, so as not to go with somebody else. When it finds you, it goes on filming. If not, the flight controller brings it back |
| in *Careful* its sensors show it no way on for a while | ends a plan and comes back to you. If they show no way to you either, the flight controller brings it back |
| the battery runs low | comes back and lands, before the flight controller has to do it |
| its own path has become so long that the flight controller could not fly it back alone before the battery is empty | comes back and lands (more below) |
| the wind is stronger than the pack can stand: see *Which pack* in section 3 | comes back and lands. The drone's own speed against the wind counts |
| the pack turns out cold or worn right after take-off | lands, or accepts only half the wind |
| the phone gets hot, drops to 15 %, or shakes too much; the cradle jams; the connection stutters | comes back and lands. At 5 % or too much heat it lands where it is |
| the camera or the flight controller falls silent | lets the flight controller return along the path it came |
| the scanning LiDAR falls silent | stops within half a second: the flight controller's own stop before an obstacle is blind then, too. After about two seconds it says so. The flight controller then flies it back along the path it came. In *Open field*, with nothing near it, it comes back to you and lands instead. If somebody is in the way home, see below |
| the app crashes or the phone dies | the flight controller notices within three seconds and acts by itself (more below) |
| you use the stop switch | lands where it is, or falls. The app gives no more orders, whatever you say, until the motors stand still, and tells you what has happened |
| the stop switch falls silent | goes on, and says that the switch could not stop it now. Better let it land then |
| its height sensor says what cannot be true, because something covers it | flies on without it, and asks you to land and clean it |
| the satellites are lost | goes below 4 m (Dragon-S) or 9 m (Dragon-L) and stays there, or lands at once if it does not know its position |
| your AirPods are gone and you are farther than 15 m (Dragon-S) or 40 m (Dragon-L; setting) | comes nearer |
| something else has taken over, and for a minute nobody says anything | flies back |
| you walk at it and it cannot get out of your way | keeps its height, and asks you to step back |
| somebody else stands or walks in its way | keeps the same distance from them as from you, 3 m (Dragon-S) or 7 m (Dragon-L): waits, goes round them or gives way. “Somebody is in the way. Holding.” It knows only people whom its camera has seen |
| somebody else has come into the picture and it is lower than 2.5 m above your feet | climbs to 2.5 m and stays there: “Somebody else is near. I stay above head height.” Only after a “stop” it keeps its place, and tells you |
| it has hovered beside a wall, a tree or anything else for 45 seconds, less than 2.3 m (Dragon-S) or 3.3 m (Dragon-L) from its middle | asks you to send it somewhere else, because it drifts a little. After a minute it comes back and lands |
| it has not recognised you for 20 seconds, although you were in the picture | stops moving with you at the next calm moment, after ten seconds at the latest, and stays in one place |

**It is set to warn before it lands by itself.** When you have not asked for the landing, it says in your ear why it comes down and that you should
step aside. Then the iPhone's loudspeaker sounds three tones and calls “Step aside!”, for everybody else. That takes at least five seconds,
and the drone stands still meanwhile. “Dragon, land” or crossed arms bring it down at once; while the loudspeaker is on, for about three
seconds, it sees your arms but does not hear you. Two landings begin while it still warns: when the drone does not know its position any more,
and when Dragon-S stands beside something and its scanner has failed. It would drift against it, and has only about three seconds.

**It is set not to come down on anybody it sees.** While somebody is right below it, within 1.5 m (Dragon-S) or 2.5 m (Dragon-L) on the
ground, it is meant to keep its height and to warn again every twelve seconds, until they have moved away, or you say “land”, or somebody
uses the stop switch. Somebody who goes out of its sight there still counts for 30 seconds. Step aside soon: while it waits it may drift by
a metre or two in a minute, and with a dead scanner it does not see the wall beside it.

Do not rely on this. While the drone warns, its camera goes on looking at you. **It does not notice somebody else who walks under it from
the side**: it only knows where its camera last saw them, if it saw them at all. So look yourself, and call them away. Whether the camera
recognises people from straight above has been tried only in the simulator. And once the drone sinks, its camera looks level and sees nobody
below.

**When the flight controller flies it home,** it looks out for nobody, on the way or where it lands. So **keep away from the place where the
drone started, and from the path between**. As long as the app runs, and its camera sees somebody there, it is set to keep the drone from that. It
says “You are in my way. Step aside, and away from where I started”, and after 15 seconds it lands the drone where it is instead, with the
warning. If its scanner has failed and something is beside it (within 3.3 m of Dragon-S, 4.3 m of Dragon-L), it does not wait for you: Dragon-S
begins to land two seconds after the failure, Dragon-L after its warning, about eight seconds after the failure.

**Two landings nobody can hold up:** when the battery comes to the level at which the flight controller goes home or lands by itself, and
when the phone is dead. The drone then comes down even if somebody stands there. If you hear the tones, or the drone hovers near you and
does not answer: step aside.

**Motors off after the landing.** In wind the flight controller sometimes does not notice that the drone stands, and lets the motors run.
Then its guard script stops them, and if that fails, the app does. The app's order would work in the air, too. So the app is set to give it only
when all of this has been true for three seconds: the drone neither rises nor sinks, the height sensor shows the height of a standing drone,
and two locks are open. The first: the flight controller itself says that it is landing, or that it stands. The second: the height sensor is
believable. When it shows “almost on the ground”, that has to fit the drone's own height within a metre, or the app takes the sensor for
covered and does without it.

**What the drone sees,** by day, if the data sheets are right (you measure it in step 7 of section 2): the scanning LiDAR one level plane
all round, at the height of the drone, about 6 m far in sunshine and 10 m in shade; the phone's depth camera about 4 m of what the camera
looks at; and it remembers what it has seen on its way. **Nothing sees what is above it**, a low branch or the edge of a roof for example,
and no sensor here sees wires, thin branches or glass. The ring sensors, an option, see 0.2 to 0.5 m by day: they help indoors and at dusk.

**Careful** and **open field.** In *Careful* the drone is set to fly no faster than its sensors can see. In the simulator, in calm air, Dragon-S
made 2.7 m/s, and Dragon-L 2.2 m/s in sunshine and 2.8 m/s in shade: enough for a walk or a slow jog. (The checklist names the upper
limit, which is a little higher.) It is meant to go round what it sees, and to stop if it finds no way. It says “I am limited by what I can
see” when you run away from it. In *Open field* you promise that nothing is in the way; the drone then does not slow down.

**What *Careful* is not good at.** These are known limits, flown in the simulator (table in section 7):

- **In wind take the 1x lens.** The 0.5x lens gives no depth, so only the scanning LiDAR sees the way ahead. Its level plane leans with the
  drone, and with the wind from behind it passes over everything. The drone then stands still, up to 25 seconds at a time, until it sees its
  way again, and you walk off: Dragon-S from 3 to 5 m/s of wind on, Dragon-L from about 8 m/s. With the 1x lens both followed a walk up to
  the strongest wind of their packs, at most about 4 m off the distance asked for. The checklist reminds you. In sunshine the 0.5x lens also
  makes them slower, 1.9 and 1.6 m/s.
- **Sharp corners.** When you turn by 90 degrees, Dragon-S looks first and then flies the new way. In wind it pauses for up to two seconds,
  gets up to 5 m farther away than you asked for, and catches up by itself.
- **Runners** get away from it, above all against the wind.
- **Narrow places.** It is set not to fly through gaps under about 3 m (Dragon-S) or 5 m (Dragon-L).
- **Things that end just below its height.** The scanner sees a hedge, a car or a wall whose top is just below its level plane only now and
  then, and a drone that hovers beside it for minutes can drift onto it. In the core's own simulation Dragon-S touched such a hedge in 1 of
  60 flights, after 80 seconds. That is why the app is set to let it hover beside things for a minute at most. If the scanner has never seen
  the thing, the app does not know of it either. So **do not leave it hovering beside things**.
- **A wall beside it, and then the scanner fails.** The drone drifts a little all the time, and now it no longer notices. In the core's own
  simulation it was within 0.3 m of the wall after 8 seconds (Dragon-S) or 21 seconds (Dragon-L) at the shortest, and after 3 or 10 seconds
  if it had been squeezed between the wall and a person. That is why the app is set to stop within half a second and to give the drone to
  the flight controller after two, or to land it. **One case is left open:** somebody stands right below it at that moment. Then it waits
  until they have stepped aside, and may meanwhile drift against the wall. So step aside quickly.
- **A covered height sensor.** Dirt or a wet leaf on the sensor that looks down makes it say that the ground is close. Until the drone
  stops believing it, it can climb above the height that you have called free: in the core's own simulation by 0.7 m (Dragon-S) or 1.4 m
  (Dragon-L), and by 2 m when the sensor got stuck at one value. It believes a sensor that goes wrong little by little; then only its greatest
  height over the start is left as a limit. Look at that sensor before every flight.
- **Other people.** The drone is set to keep its distance only from people whom its camera has seen in the last seconds: 3 after they walked
  out of the picture, 10 if they stood, and among many people the twelve nearest. Nobody else exists for it: not somebody who comes from the
  side or from behind, or who walks under it. A wall or a tree that is too close comes first: the drone moves away from it, at up to 0.5 m/s,
  even towards somebody. And somebody who walks at it at the edge of its area pushes it over that edge, in the core's own simulation by up to
  0.8 m (Dragon-S) or 1.3 m (Dragon-L). A small child looks farther away than it is: in the core's own simulation the drone passed one
  of 1.2 m at 2.7 m (Dragon-S) or 6.1 m (Dragon-L) instead of 3 and 7 m.
- **Lower than people's heads.** Nothing on the drone sees somebody right below it, except for the narrow beam of the height sensor: in the
  core's own simulation Dragon-S came down past their head and touched them in 20 of 20 flights when they stood 0.3 m beside that beam. So no
  shot begins lower than 2.5 m above your feet. While anybody else was in the picture or in the drone's way during the last 30 seconds, it
  is set not to go lower than that, whatever you ask for, and also a plan is flown at that height: “Somebody else is near. I stay above head
  height.” It goes lower again only when you ask for it once more, and then says “Nobody else may be near. I do not see who is below me.”
  Take that seriously: **the rule only covers people whom the camera has seen.** And it does not count for a landing.
- **Somebody who looks like you.** The app compares people by their pictures, and that is mostly their clothes. Two people in the same
  jacket may be one for it. In the simulator somebody who differed from you only a third as much as a stranger does walked through the
  picture while the drone looked elsewhere: **Dragon-S went on with them in 27 of 48 flights**, Dragon-L in 3 of 48. With an ordinary
  stranger neither did, in 24 flights. So among people who are dressed like you take *Stay there*, and when you have been out of its sight,
  look whether it has really found you.
- **When it cannot tell you from others.** While the drone follows the wrong person, it does not know where you are. So it is set to move
  with you only if the comparison works for you, that day and on your iPhone. Before the start the app needs ten comparisons in a row within
  three seconds in which you look like yourself by 60 % or more, and everybody else in the picture by less than 40 %. If it does not get
  them within ten seconds it says “I cannot tell you apart from others well enough today. I will stay in one place.” Then there is only
  *Stay there*, with photos, films and the panorama. It refuses every other shot, plans, and closer, farther, higher or lower, until the
  comparison works; it goes on trying. The same happens in the air when for 20 seconds there have not been five comparisons in a row of 60 %
  or more although you were in the picture. **None of these numbers has been measured with real pictures.** And alone in the picture you
  will pass almost always, because the app measures you against yourself: whether it takes a stranger for you, only the test in step 10 of
  section 2 shows.

**The ceiling.** Because nothing sees upwards, the drone is set to stay below 3 m (Dragon-S) or 5 m (Dragon-L) above your feet in *Careful*.
That is enough to follow you and to circle you, but a dronie, a rocket and a view from above end there. The drone then says “I am at my
ceiling”, and what to say if the sky is free. Look up first, also where you are going. Then say how much is free, for example “Dragon,
ceiling 9 metres”, or set it before the start on the page *Fly*. Less than 3.5 m (Dragon-S) or 4 m (Dragon-L) is too little for it. With
more height it can also fly over something that is in its way.

**Name the height that is really free.** The drone is set to stay 1 m below it, and 2 m from 20 m on, because its own height can be off. In
the core's own simulation it was off by about 1 m close to the ground and once by 2.2 m at 40 m. After every flight the ceiling goes back to
3 or 5 m.

**When the phone fails,** the flight controller flies alone, slowly and without looking for obstacles. It does the same when the
battery gets low or the drone gets out of its area and the app has not acted before. What it is set to do follows from two settings:

| *I walk on* | *Obstacles* | The flight controller |
|---|---|---|
| off | either | follows its own path back, nose first at 2 m/s, and lands where it started. During the *First flights* it lands where it is |
| on | *Careful* | **lands where it is**, without climbing first. Do not let it follow you over water, a drop or thick brush |
| on | *Open field* | climbs to 5 m, flies straight to a place where it has been on this flight, 5 m (Dragon-S) or 9 m (Dragon-L) or more from where it last knew you, and lands there. Only where the sky is free |

In strong wind the beginning of such a return looks rough: the drone turns its nose homewards at once and leans far, Dragon-L for a moment
by more than 50 degrees (seen in the simulator, near the end of its Li-ion pack).

**How long a path may get.** The flight controller flies back slowly, because it sees nothing: along its own path it makes about 1.4 m/s.
The app adds up that path all the time, without the loops, which the flight controller leaves out. It is set to turn back while the battery
should still last for the whole way home, the landing and 30 seconds more, and says “The way back along my path is getting long for this
battery”. If you walk over ever new ground, that happens after the path that the table in section 3 gives for each pack. With *I walk on*
there is no such limit. The plan editor warns about paths that are too long.

**The wind** on the screen is worked out from how far the drone leans. It is right within about 2 m/s and reads low when
the wind comes from the side of the phone, because the drone then leans less.

## 6. Rehearse on the Mac, without a drone

ArduPilot's simulator flies the drone on the Mac, with the drone's real settings. The app plays a person who stands in front
of it, turns round once when “land now” has gone off, and walks round a square while the drone films. Your voice, the checklist,
the screens and all decisions are real; the camera's picture and the arm signs are not part of it.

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

The **stop switch** is the Mac's keyboard, in the window of the Terminal: `l` and Return switches “land now” on, and the same once more
switches it off. `m` is “motors off”, which works only while “land now” is on, as on the real handset. `r` switches the handset off
and on. “Land now” is on at the beginning, as it should be: press **Ready to fly** in the app, switch it off, and say “Dragon, take off”.
The simulated person raises both arms some seconds later if you say nothing.

## 7. What has been checked, and what has not

| What | How it was checked |
|---|---|
| Everything the app decides: messages to the flight controller and the link board, settings, flight states with every failsafe, speech commands, arm signs, plans, obstacle points, battery and wind estimates | 300 unit tests, on Linux and on Apple's machines with Xcode 26 and 27 |
| The same code flying ArduCopter 4.7.3 with the drones' real settings, both drones | simulated flights on Linux, results below |
| The part that runs in the app in real time | a simulated flight with each drone in real time, on Linux and on one of Apple's machines, with the commands of section 6: status five times a second, longest gap 0.25 s on Linux, and less than a second on the busy Mac |
| The app as a whole | built for the iPhone on Apple's machines, with Xcode 26 and 27. Its seven tests pass in Apple's iPhone simulator, which has no camera, no Bluetooth and nobody's finger: record a film and level it, the direction of the picture, all screens for both drones, status on the screen, the part that notices a finger, the tones of the count, the texts that ask for permissions |

**Never checked, because it needs a real iPhone and a real drone.** Go through this list at home and in the field, and do not
trust any of it before you have seen it work:

| What | What to look at |
|---|---|
| Finding people in the picture | tab *Fly*: is there a frame round you at 5, 10, 20, 40 m, in sun, shade and against the light? Among other people? And from a balcony, with somebody right below the phone? |
| Telling you from other people | the test in step 10 of section 2: you above 40 %, better 60 %, whenever you come back, everybody else below 40 %. All the thresholds for that (40, 60 %, ten in three seconds, 20 seconds) are guesses until then. After a flight the log has the same two numbers (`alike`: you, others). *Drone, Readings, Looking for people*: 10 pictures per second or more, at most 40 ms for a comparison |
| The direction the camera looks | *Drone, Phone cradle*: the measured angle, with the phone in both ways up |
| Arm signs | each one at 5, 10 and 15 m |
| Voice | from 10, 20 and 30 m, in wind, and with the motors running |
| The stop switch: handset, receiver, and what the app shows of it | steps 6, 11 and 13 of section 2 |
| The start: that a touch on the screen begins it anew, and that the count can be heard | steps 11 and 12 of section 2: somebody presses *Try the count's sound* while you stand 30 m away, with the AirPods connected and without |
| The warning before a landing that nobody has asked for | the same button: you must hear the tones 30 m away, and the app must hear you through the AirPods again two seconds after the last one |
| Bluetooth | pairing; ten minutes connected, then *Link board, Longest silence* below 0.3 s; walk 100 m away and come back |
| Heat and battery of the phone | 20 minutes of filming in the sun |
| Films, photos, level horizon, copies in the photo library | film while you tilt the phone, then make the level copy |
| The light measurement that chooses “by day” or “dim light” for each sensor | *Drone, Readings, Light* in the sun, in shade and at dusk |
| The phone's depth camera | only through the flight log |
| Shaking of the phone under a flying drone, wind on a real airframe, how far the sensors see | the stages of docs/flight-test-plan.md |

**What the simulated camera assumes.** A lens that sees 72° across and 44° up and down. 15 pictures a second, 5 % of them
without the person although they are there. The result comes 60 to 140 ms after the picture. The edges of the frame are off by
1.5 % of the person's height from picture to picture, by another 2 % that drifts slowly, and by a constant 1.5 %. The camera's
angle is off by a constant 0.5° and jitters by 0.15°. The looks of a person are a made-up list of numbers, different enough for the app's
own comparison to tell two people apart, and somebody whom it has seen only from the front looks like a stranger from behind. Only the sessions
“a stranger while the camera looks elsewhere”, “somebody else in the way” and “asked to go low beside somebody” have a second person, and
nobody hides anybody else from the camera. If the real camera is worse, the real flights will be.

**What the simulated sensors assume.** The scanning LiDAR sees 10 m far, in the session “full sunshine” 6 m. There are no ring sensors,
except in the sessions “roof”, 1.5 m far at dusk, and “scanner silent, ring fitted”. Every obstacle is a post or a round house that reflects
well.

**Left out:** automatic tuning without sticks, and free requests in your own words with Apple's language model.

**For a later version:** when its path gets too long, the app could tell the flight controller to fly straight to a point near you
from then on, as it already does with *I walk on* in an open field, instead of ending the flight.

The swing figure is the speed, in degrees per second, with which the drone tips to and fro in a hover. In the simulator good
tuning gave 1 to 5 in wind up to 7 m/s, tuning that was much too soft 12 to 27, and much too hard 200 and more. That is where
the mark of 10 comes from; no real drone has confirmed it.

### Results of the simulated flights

How to read the misses in strong wind: the drones then fly farther away from you than asked, on purpose. The core keeps room for a gust that
pushes the drone towards you. You are smaller in the picture, but not cut off. In *Careful*, in strong wind, Dragon-L also does not hold the
picture as steady as it should. The flights do not repeat exactly: the same matrix, flown twice with the same app, passed 38 and 36 of 44;
the table shows the second time.

<!-- results: written by ios/Tools/publish_results.py from ios/TestResults -->

**Whole flights and failures: 133 of 133 passed**, 68 sessions, Dragon-S with its LiPo pack and Dragon-L with its Li-ion pack where nothing else is said. All of them, with every check: [sitl_sessions.md](TestResults/sitl_sessions.md). (P1 to P15 in their names are the rules in [ardupilot/README.md](../ardupilot/README.md).) Flown on 2026-12-28 with `core` 35eabee, `ios/DragonKit/Sources` e083dd0, `ardupilot/params` d22aefe, `ardupilot/scripts` d8a3ff3, `sim` d22aefe.

- Dragon-S, LiPo pack, phone dead a second before the app would have turned back because of its long path: 132 m of path took 79 s, the app had reckoned with 92 s; 585 mAh were left until “critical”.
- Dragon-L, Li-ion pack, phone dead a second before the app would have turned back because of its long path: 857 m of path took 438 s, the app had reckoned with 573 s; 509 mAh were left until “critical”.
- Dragon-L, LiPo pack, phone dead a second before the app would have turned back because of its long path: 234 m of path took 140 s, the app had reckoned with 161 s; 932 mAh were left until “critical”.

**Filming in wind: 26 of 28 passed**, LiPo packs. Wind, the strongest that these allow: Dragon-S 7 m/s with gusts to 10, Dragon-L 13 m/s with gusts to 17. The numbers are what 95 % of the pictures stay below: how far the person is from their place in the picture (72° wide), and how far the drone is from its distance. Bold: beyond the mark of 8°, or of 2 m (S) and 3 m (L). The person was out of the picture for 0 seconds in all flights together.

| Shot | Air | S: off its place | S: off its distance | L: off its place | L: off its distance |
| --- | --- | --- | --- | --- | --- |
| following a walk, 1.4 m/s | calm | 4.2° | 0.8 m | 3.0° | 1.9 m |
| following a walk, 1.4 m/s | wind | 4.5° | 1.5 m | 5.5° | 1.7 m |
| following a walk, 1.4 m/s | gusts | 4.5° | **4.2 m** | 6.0° | **3.0 m** |
| following a run, 3.5 m/s | calm | 3.3° | - | 3.8° | - |
| following a run, 3.5 m/s | wind | 4.1° | - | 4.7° | - |
| following a run, 3.5 m/s | gusts | 4.0° | - | 7.2° | - |
| circle | calm | 1.6° | 0.3 m | 1.1° | 0.3 m |
| circle | wind | 2.4° | 1.3 m | 3.7° | 1.1 m |
| circle | gusts | 3.1° | 1.4 m | 5.1° | 1.2 m |
| dronie | calm | 1.5° | - | 5.5° | - |
| dronie | wind | 2.4° | - | 6.3° | - |
| dronie | gusts | 3.9° | - | 7.4° | - |

**The same walk in *Careful*: 10 of 16 passed.** With the 1x lens the pictures come with depth, with the 0.5x lens only the scanning LiDAR sees the way ahead. “Stood still” is the longest time in one piece.

| Lens | S: wind | S: off its distance | S: stood still | L: wind | L: off its distance | L: stood still |
| --- | --- | --- | --- | --- | --- | --- |
| 1x | 0 m/s | 0.8 m | 0 s | 0 m/s | 1.3 m | 0 s |
| 1x | 3 m/s | 0.9 m | 0 s | 5 m/s | 1.5 m | 0 s |
| 1x | 5 m/s | 1.0 m | 1 s | 8 m/s | 2.0 m | 2 s |
| 1x | 7 m/s | **2.1 m** | 1 s | 13 m/s | **3.4 m** | 1 s |
| 0.5x | 0 m/s | 0.9 m | 0 s | 0 m/s | 1.2 m | 0 s |
| 0.5x | 3 m/s | 1.3 m | 0 s | 5 m/s | 1.2 m | 0 s |
| 0.5x | 5 m/s | **19.7 m** | 25 s | 8 m/s | **10.9 m** | 8 s |
| 0.5x | 7 m/s | **18.4 m** | 10 s | 13 m/s | **14.2 m** | 4 s |

- Dragon-S, lost phone, wind: passed; SmartRTL 3.0 s after the phone went silent, 42 m away; 0.10 m from the take-off point.
- Dragon-S, tree, wind: passed; nearest 3.23 m from the drone's middle (gap 1.30 m, may be off by 0.10 m).
- Dragon-L, lost phone, wind: passed; SmartRTL 2.6 s after the phone went silent, 81 m away; 0.37 m from the take-off point.
- Dragon-L, tree, wind: passed; nearest 3.04 m from the drone's middle (gap 2.30 m, may be off by 0.10 m).

All numbers: [sitl_wind.md](TestResults/sitl_wind.md). Flown on 2026-12-28 with `core` 35eabee, `ios/DragonKit/Sources` e083dd0, `ardupilot/params` d22aefe, `ardupilot/scripts` d8a3ff3, `sim` d22aefe.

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
ios/Tools/sync_generated.sh                                    # after changes in ardupilot/, sizing/, sim/results or the link board's header
WRITE_README=1 swift test --filter ReadmeTests                 # and then this: the table of battery packs in this file
```

- After a change in `core/include`, delete the folder `.build` first. The Swift package manager does not notice changed C
  headers and builds a program that crashes.
- The version numbers of the core, the settings and the app that were flown stand in `TestResults/*.json`.
- `.github/workflows/ios.yml` runs the tests and builds the app after every push.
