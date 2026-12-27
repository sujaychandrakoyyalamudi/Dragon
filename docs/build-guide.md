# Build guide

From boxes of parts to a drone that is ready for stage 1 of the [flight-test plan](flight-test-plan.md).
Both drones are built the same way; where they differ, the step says so.

**Nothing in this repository has been built yet.** Every step below comes from data sheets, drawings and
simulation. Where a step does not match the part in your hand, stop and find out why; do not force it.
Before the first battery goes in, have someone who builds drones or electronics look over the wiring. A local
FPV or model-flying club is the easiest place to find that person.

## 1. Rules for the whole build

1. **Propellers stay off** until stage 2 of the flight-test plan tells you to fit them. Every bench step in
   this guide, in the flight-controller set-up and in the Dragon Link guide is done without propellers.
2. **The first battery on any new wiring goes through a smoke stopper** (a plug with a fuse or a lamp that
   limits the current). It turns a wiring mistake into a tripped fuse.
3. **Batteries.** Charge them in the fire-resistant bag, on a surface that cannot burn, and stay in the room.
   Never charge a pack that is swollen, dented or colder than 5 °C. Never cut both leads of a battery at once.
4. **One change at a time.** Add one part, test, then add the next. When something stops working you know
   which part did it.
5. **Soldering.** Open a window. Wear glasses when cutting wire and when soldering battery leads.

## 2. Tools and supplies

You said you can solder, so you may own most of this. Prices are rough.

| Item | Why | About |
|---|---|---|
| Soldering iron, 60 W or more, with a 2 to 3 mm chisel tip and a fine tip | battery leads need heat; the small pads need the fine tip | $30 to $80 |
| Leaded 63/37 solder 0.8 mm, flux pen | lead-free is much harder on big pads | $15 |
| Multimeter with a beeper | every check in this guide | $20 |
| Smoke stopper with XT60 plugs | rule 2 | $10 |
| Hex drivers 1.5, 2.0, 2.5 mm; 5.5 and 8 mm nut drivers | frame screws, propeller nuts | $15 |
| Flush cutters, tweezers, wire stripper | | $15 |
| Blue thread-locker | only where a metal screw goes into metal and touches no plastic. The motor screws, and Dragon-S's propeller screws, are bought with a dry nylon patch on their thread instead ([hardware/cad/README.md](../hardware/cad/README.md), section 5). Liquid thread-locker can crack the propellers and attacks other plastics | $6 |
| Heat-shrink tube, polyimide tape, small cable ties, double-sided foam tape | insulation and tidy cables | $12 |
| Silicone wire: 12 AWG (Dragon-L battery lead), 14 AWG (Dragon-S battery lead), 22 AWG, 28 AWG | see section 5 | $15 |
| Braided sleeve, 6 and 8 mm wide | over every wire that crosses a carbon edge: carbon cuts through insulation and conducts | $6 |
| Wet sandpaper, 240 grit, and a dust mask | the cut edges of the carbon plates are sharp; sand them wet | $5 |
| Kitchen scale, 1 g steps | weigh the finished drone; the settings and the wind limits depend on the mass | $10 |
| Infrared thermometer | motors and battery after the first flights: Dragon-S's small motors work hard under their guards ([flight-test-plan.md](flight-test-plan.md), stage 2) | $15 |
| USB-C data cable | flight controller and Dragon Link to the Mac | |

## 3. The order of work

| Step | What | Where it is described |
|---|---|---|
| 1 | Order the circuit boards first: they take the longest (two to three weeks) | [hardware/pcb/README.md](../hardware/pcb/README.md), section 2 |
| 2 | Order one motor of each type and test it before buying the other three | [flight-test-plan.md](flight-test-plan.md), stage 0 |
| 3 | Order the remaining parts and the frame parts | [BOM.md](BOM.md), [hardware/cad/README.md](../hardware/cad/README.md) |
| 4 | Flight controller on the desk, by USB only: firmware, guard script, settings. Then the stop switch: bind the receiver to the handset and set the handset up | [ardupilot/README.md](../ardupilot/README.md), steps 1 to 3 and "Stop switch" |
| 5 | Dragon Link on the desk: solder its four hand-fitted parts, first power, firmware, one sensor | hardware/pcb/README.md, steps 9 to 19; [firmware/link/README.md](../firmware/link/README.md) |
| 6 | Build the airframe | hardware/cad/README.md, section 7, and the `Build it` tab of each 3D design. The propellers, and on Dragon-S the guards above them, go on last |
| 7 | Wire it | section 4 to 6 below |
| 8 | Checks before the first battery, then first power | sections 7 and 8 below |
| 9 | Calibrate and check on the bench | ardupilot/README.md, steps 4 to 9 |
| 10 | The app: pair the phone and go through its first-time steps, propellers off | [ios/README.md](../ios/README.md), section 2 |
| 11 | Fly, in stages | flight-test-plan.md, from stage 1 |

Do steps 4 and 5 before the parts are screwed into the frame. A board that does not start is much easier to
deal with on the desk.

## 4. How everything connects

```
                        ┌────────────────────────── battery lead (XT60) ──────────────────────────┐
                        │                                                                          │
                  ESC battery pads  (+ the capacitor that comes with the ESC, stripe to minus)     │
                        │      │                                                                   │
                        │      └── 22 AWG ──► Dragon Link  J1  (+ and -)                           │
                        ▼
   motors 1-4 ◄── ESC ◄── flight controller ──► 5 V pads: GPS, flow sensor, Remote ID module
                               │   │   │
              UART1 (TX1, RX1) │   │   └── UART4 ◄──► flow and height sensor (looks down)
            ┌──────────────────┘   └────── UART3 + SDA/SCL ◄──► GPS and compass (on the mast)
            ▼
   Dragon Link "FC" socket          output 5 (signal) + GND ──► Dragon Link J3
   Dragon Link J2  ──► cradle servo (power from the Link, signal passed through from J3)
   Dragon Link J6 ──► scanning LiDAR                    Dragon Link ports 0-6 ──► seven sensor pods (option)
   Dragon Link radio  ~~~ Bluetooth ~~~  iPhone in the cradle (no cable in flight)
   flight controller UART6 (TX6, RX6) ◄──► stop-switch receiver  ~~~ 2.4 GHz ~~~  handset in your pocket
```

The servo, the pods and the LiDAR get their power from the Dragon Link, never from the flight controller. A
stalled servo could otherwise pull the flight controller's 5 V down and restart it in the air.

## 5. Every connection

Names on the flight-controller side are the names printed on the board or in its drawing. Dragon-L's board
(MicoAir743v2, 30.5 mm) has sockets and comes with leads. Dragon-S's board (MicoAir743v2-AIO) has solder pads
with the same names.

| From | To | Wire | Notes |
|---|---|---|---|
| Battery lead, red and black | ESC pads + and - | Dragon-S 14 AWG, about 5 cm; Dragon-L 12 AWG, 8 to 10 cm; XT60 plug, a sleeve over both wires where they pass carbon | Red to +. Check with the beeper that + and - are **not** joined before any battery comes near |
| Capacitor from the ESC's box | the same ESC pads | its own legs, as short as possible | Stripe on the can is minus. If none came with it: 470 uF (Dragon-S) or 1000 uF (Dragon-L), 35 V, low-ESR. The Dragon Link's protection was calculated with 470 uF in place |
| Motor, three wires each | ESC motor pads of the nearest corner | as supplied, shortened | Any order. A motor that turns the wrong way is corrected later by swapping two of its three wires |
| Dragon-L only: ESC | flight controller | the 8-wire lead in the box | Plug in at both ends. It carries the four motor signals, current and ESC data |
| Dragon Link J1, + and - | ESC battery pads, next to the capacitor | 22 AWG, twisted | Not to the plug and not to the flight controller: the spike protection assumes this spot |
| Dragon Link "FC" socket | flight controller UART1 | half of a 4-wire JST-SH cable | **The colours mislead, see section 6.** Link TX to RX1, Link RX to TX1, GND to GND. The flight controller's 5 V pad of that port stays empty |
| Flight controller output 5 (pad M5 or S5) and a GND pad | Dragon Link J3, signal and GND | 28 AWG pair, twisted | On Dragon-L the M5 pad sits in the same row as VBAT: battery voltage. Do not touch VBAT with this wire |
| Cradle servo plug | Dragon Link J2 | servo's own lead | The three pins are GND, 5 V and signal, marked on the board. Brown or black wire to GND, orange or white to signal |
| GPS and compass module | flight controller: 5 V, GND, TX3, RX3, SCL, SDA | lead in the box, or 28 AWG | Module TX to RX3, module RX to TX3, SCL to SCL, SDA to SDA |
| Flow and height sensor | flight controller: 5 V, GND, TX4, RX4 | lead in the box | Sensor TX to RX4, sensor RX to TX4. Mount it with its arrow pointing forward, looking down, nothing in its view |
| Remote ID module | flight controller 5 V and GND | 28 AWG | It needs 3.3 to 17 V: **never battery voltage on Dragon-L** (25 V). It has no data wire |
| Stop-switch receiver (RP1 V2 in Dragon-S, RP3 V2 in Dragon-L) | flight controller: 5 V, GND, TX6, RX6 | its own four wires, or 28 AWG | Receiver TX to RX6, receiver RX to TX6. Place and antenna as the airframe guide shows: the antenna away from carbon, the battery and the Dragon Link's antenna. Without a receiver that hears its handset the drone will not arm |
| Sensor pods, seven, only with the ring option | Dragon Link ports 0 to 6 | JST-SH 4-wire cables, pin 1 to pin 1 ("Qwiic") | Which pod on which port: the layout table in firmware/link/README.md. Port 7 stays empty |
| Scanning LiDAR | Dragon Link J6 | JST-ZH 4-wire, pin 1 to pin 1 | **Test the cable first with the power off**, hardware/pcb/README.md section 4. A reversed cable can destroy the LiDAR |
| microSD card | flight controller slot | | Needed: the drone refuses to arm without the guard script on it |

Battery plugs: the drone's lead gets an **XT60** on both drones, and every pack in the parts list comes with
one. Buy no pack with a smaller plug and use no adapter: an XT30 is rated for 15 A, which is less than
Dragon-S takes in a hover. The settings hold both drones' LiPo packs to 60 A, the XT60's rating.

Motor positions and spin, seen from above with the camera end forward. This is the order the settings expect:

| Output | Corner | Spins | Propeller |
|---|---|---|---|
| 1 | back right | clockwise | clockwise type |
| 2 | front right | counter-clockwise | counter-clockwise type |
| 3 | back left | counter-clockwise | counter-clockwise type |
| 4 | front left | clockwise | clockwise type |

The motor test in step 6 of the flight-controller set-up proves the order and the directions before any
propeller is fitted. Do not trust this table over that test.

## 6. Three cables that are easy to get wrong

**The lead between Dragon Link and flight controller.** It is made from a "Qwiic" cable cut in half, and on
this socket its colours do not mean what they usually mean:

| Dragon Link "FC" socket | Colour of a Qwiic cable | Solder or plug to |
|---|---|---|
| pin 1, empty | black | nothing. Cut it short and cover the end |
| pin 2, TX | **red** | flight controller **RX1** |
| pin 3, RX | blue | flight controller **TX1** |
| pin 4, GND | **yellow** | flight controller **GND** |

Red is a signal here, not 5 V, and yellow is ground. Put a piece of tape with "TX / RX / GND" on the lead when
you make it.

**The LiDAR lead.** The socket's order agrees with the LiDAR's own data sheet, but a cable can still be made
the other way round, and 5 V on the wrong pin destroys the LiDAR. Follow the cable test in
hardware/pcb/README.md, section 4, before the LiDAR is ever plugged in.

**The pod cables.** They must join pin 1 to pin 1. Some JST-SH cables are crossed. Check one with the beeper:
the first contact at one end must beep to the first contact at the other end, counted from the same side with
both plugs lying the same way up.

## 7. Checks before the first battery

Do these with the multimeter, in this order. Any "no" means stop.

1. Beeper across the battery plug's + and -: **no beep.** (A short beep while the capacitor fills is normal;
   a steady beep is a short circuit.)
2. Beeper from the battery + to every 5 V pad you used, and to the servo's red wire: no beep.
3. Beeper from battery - to every GND you used: beep.
4. Look at every solder joint: shiny, no whiskers of wire, no blob touching its neighbour.
5. Nothing metal can touch the carbon plates: carbon conducts. Every board stands on its spacers, and bare
   pads near carbon are covered with tape.
6. Motor screws: when tightened they must not touch the windings inside the motor. Look through the motor's
   base. Use the screw length the airframe guide gives.
7. The antenna end of the Dragon Link is clear of carbon and metal by 15 mm.
8. The phone cradle moves through its whole travel by hand without touching a cable, a leg or a propeller
   circle.
9. Weigh the drone with battery and phone. Write the number down; section 9 uses it.
10. The battery lead and the small balance plug are tied down where the airframe guide shows. Pull on each:
    neither can reach a propeller. On Dragon-S the cap is on the lead's solder joints, and the liners are in
    the plate's windows where wires pass.

## 8. First power, without propellers

1. No phone in the cradle yet. Smoke stopper between battery and drone.
2. Plug in. The ESC plays its start tune through the motors, the flight controller's light comes on, the
   Dragon Link's light blinks. If the smoke stopper trips or anything gets warm, unplug and go back to
   section 7.
3. Leave it on for a minute and feel the boards and the ESC: warm is fine, too hot to touch is not.
4. Unplug, take the smoke stopper out, plug in again.
5. Continue with step 4 of the flight-controller set-up in ardupilot/README.md, then with the app. From now on
   switch the stop-switch handset on before the drone: the drone does not arm until it hears it. Once the
   propellers are on, also set "land now" on before you plug the battery in, and leave it on while a hand is
   at the drone: the flight controller is set to refuse to start the motors while it is on, and step 9 of that
   set-up checks on your drone that it does.

## 9. When the drone is built

- **Mass.** The numbers in this repository were calculated for the masses in the table of
  [DESIGN.md](DESIGN.md). Hover power grows faster than mass: each 1 % of extra mass costs about 1.5 % of
  flying time. If your Dragon-S is more than 3 % heavier, or your Dragon-L more than 5 %, put the real mass into `sizing/vehicles/` and run the
  sizing again, and take 1 m/s off the rated wind until stage 7 of the flight tests has shown what your drone
  holds.
- **Centre of gravity.** With phone and battery fitted, the battery strapped in but **not plugged in**, lift
  the drone by two fingertips under the frame, left and right of the centre. It should hang level. On Dragon-L, if the nose drops, move the battery back, and the other way
  round. On Dragon-S the pack only slides sideways: if its nose or tail drops by more than a few degrees, find
  the part that is heavier than planned.
- **Remote ID.** Add the module's serial number to your FAA registration before the first flight outdoors.
- **Then:** [flight-test-plan.md](flight-test-plan.md), stage 1.
