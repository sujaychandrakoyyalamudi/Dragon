# Dragon airframes: CAD, parts and numbers

Two camera drones that carry an iPhone Pro in a tilting cradle: **Dragon-S** (small, guarded propellers) and **Dragon-L** (7-inch propellers, for wind). Nothing here has been built or flown. Every number comes from the CAD model, and every strength result is an estimate. Someone qualified should check these files before you order parts or fly.

**State:** Dragon-S is built first, and its rows, files and pictures are up to date. It has a new layout: the phone hangs under the middle, in the gap between the front and the rear propellers, and the battery lies above the plate. Its standard build has the scanner on top. The seven short-range sensors are an option. Dragon-L's still show its earlier version, with the battery on top. That changes next.

| Dragon-S | Dragon-L |
|---|---|
| ![Dragon-S](dragon_s/pictures/iso.png) | ![Dragon-L](dragon_l/pictures/iso.png) |

## 1. Designs and files

| | Dragon-S | Dragon-L |
|---|---|---|
| 3D design with `Try it` and `Build it` tabs (private) | https://claude.ai/artifact/Jp7eA1f8rNf7V7PXqFE85M | https://claude.ai/artifact/PRFU3dQukuc6YKwBjfxCVB |
| Whole assembly | `dragon_s/dragon_s.step` | `dragon_l/dragon_l.step` |
| Plates for a cutting service, one DXF each, in mm, finished size | `dragon_s/plates_dxf/` | `dragon_l/plates_dxf/` |
| Printed parts, STL (in mm) and STEP | `dragon_s/prints/` | `dragon_l/prints/` |
| Pictures: iso, front, underside | `dragon_s/pictures/` | `dragon_l/pictures/` |
| Source that generates every part (Partdown text) | `dragon_s/partdown/` | `dragon_l/partdown/` |

The 3D design rebuilds itself from the Partdown files. A size is changed in its `param` line, and the exports are then made again.

**Frame.** Dragon-S: one 2 mm carbon plate under a printed four-ring guard. The phone's cradle hangs under the plate's middle, in the gap between the front and the rear propellers. A printed rail stands on the plate. The battery slides into it right above the phone. Its deck carries the scanner, the link board toward the nose, and the satellite receiver at the tail. Dragon-L: four 5 mm carbon arms clamped between a 2.5 mm bottom plate and a 2 mm clamp plate, with a 2 mm top plate on aluminum standoffs. The legs are carbon tubes. Dragon-S has none at the front right, where the ultra-wide camera would see it. Its right leg stands beside the phone instead. The cradle is the same unit on both. It is built once, with Dragon-S, and moves over with four screws (see section 7).

| | Dragon-S | Dragon-L |
|---|---|---|
| Overall size, width x length x height | 221 x 253 x 228 mm | 331 x 352 x 249 mm with the scanner, 225 mm high without |
| Circles the propellers sweep | inside the guard | 390 x 390 mm |
| Motors, from the center | **72 mm ahead/behind and 54 mm aside** | 106 mm and 106 mm |
| Take-off mass, Li-ion pack | 826 g, 836 g with the short-range sensors | 1,369 g (1,305 g without the scanner) |
| Take-off mass, LiPo pack | 822 g, 833 g with the short-range sensors | 1,283 g (1,218 g without the scanner) |

## 2. Numbers for the simulator, the firmware and the app

Body axes: x forward, y right, z down. The origin is the center of the four motors at the height of the main plate's top face. The propeller discs are at z = -0.0226 m (S) and -0.0310 m (L).

### (a) Mass, line by line (g)

| Item | S planned | S in CAD | L planned | L in CAD |
|---|---:|---:|---:|---:|
| Frame: plates, guard or feet, battery tray, rail, mast, brackets, standoffs | 110 | **137.4** | 215 | 193.8 |
| Legs with tips | 12 | 13.1 | 25 | 21.0 |
| Flight and speed controller | 10 | 10.0 | 24 | 24.0 |
| Satellite receiver | 7.7 | 7.7 | 10.5 | 7.5 |
| Flow and range sensor | 1.5 | 1.5 | 8 | 8.0 |
| Link board | 10 | 10.0 | 10 | 10.0 |
| Seven short-range sensors with screws and part of each cable: an option on S, in the total on L | 18 | (10.2) | 18 | 10.2 |
| Tilt servo with its arm | 9.5 | 9.9 | 9.5 | 9.9 |
| Cradle without servo and phone (L: with its plate or boom) | 26 | **50.7** | 45 | 48.5 |
| Scanner and its stand | - | **47.1** | 57 | 64.0 |
| Remote ID module | 5 | 5.0 | 5 | 5.0 |
| Stop-switch receiver with antenna | - | 2.7 | - | - |
| Wiring (CAD: the capacitor only) | 10 | 3.0 | 15 | 5.0 |
| Battery lead, straps, screws and nuts | 17 | 24.9 | 20 | **68.0** |
| Small parts (CAD: the grip pad only) | 5 | 0.8 | 5 | 3.4 |
| Motors | 72 | 72.0 | 216 | 216.0 |
| Propellers with their screws or nuts | 9.2 | 11.3 | 22 | 29.6 |
| Phone | 211 | 211.0 | 211 | 211.0 |
| Li-ion pack | 208 | 208.0 | 434 | 434.0 |
| **Total with the Li-ion pack** | **742** | **826** | **1,350** | **1,369** |
| LiPo pack instead | 205 | 205.0 | 349 | 349.0 |
| **Total with the LiPo pack** | **739** | **822** | **1,265** | **1,283** |

Wires, the rest of the sensor cables, glue and tape are not drawn. Expect about 15 to 20 g more on the scale, on either drone.

**Dragon-S is 84 g over the plan.** The scanner, which the plan left out, adds 47.1 g, the frame 27.4 g, the cradle 24.7 g, the screws, lead and straps 7.9 g, the stop switch's receiver 2.7 g, and smaller lines 3.6 g. The short-range sensors that stay off, and lines that are not fully drawn, take 29 g off again. This layout aimed at 825 g. It is 1.1 g over, because the satellite receiver went up to the deck's height, further from the phone's magnets.

| Heaviest structural item | Mass | Lighter version | Would it still pass? |
|---|---:|---|---|
| 1. Guard frame | 89.9 g | ring walls thinner than the present 1.5 mm | **No.** The knock passes at 1.67 against 1.5. Before the front right ring got a thicker lip, it came to 1.49. |
| 2. Base plate | 27.5 g | 1.5 mm instead of 2: 6.9 g less | **Not known.** No stress check covers this plate. It would keep about 42 % of its stiffness in bending, and the guard leans on it: see section 3. |
| 3. Top rail | 19.5 g | walls 1.4 mm instead of 1.6: about 1 g less | **Not tested.** Its weakest check stands at 4.79 against 2. But the battery and the scanner would swing more slowly on it. Now they swing at about 47 Hz, by my own estimate. |
| 4. Legs with tips | 13.1 g | 10 mm shorter: 0.8 g less | **Strong enough, but too short.** The phone's ground clearance would drop from 15.4 to 5.4 mm, below the 15 mm asked for. |

The cradle's hanger (12.7 g) already bends 2.94 mm of the 3 mm allowed, so it cannot get lighter.

### (b) Center of gravity and inertia, phone level

| Case | Mass (kg) | CG forward (mm) | right | down | Ixx roll (kg m2) | Iyy pitch | Izz yaw | Ixz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| S, Li-ion: standard | 0.8261 | 0.0 | 0.0 | 0.5 | 0.00372 | 0.00370 | 0.00311 | -0.00003 |
| S, LiPo: standard | 0.8224 | -0.1 | 0.0 | -0.4 | 0.00386 | 0.00371 | 0.00309 | -0.00002 |
| S, Li-ion, with the short-range sensors | 0.8363 | -0.2 | 0.0 | 0.3 | 0.00379 | 0.00381 | 0.00327 | -0.00004 |
| S, LiPo, with the short-range sensors | 0.8326 | -0.2 | 0.0 | -0.7 | 0.00393 | 0.00382 | 0.00326 | -0.00003 |
| L, Li-ion | 1.3690 | -0.1 | 0.8 | -20.0 | 0.00843 | 0.01393 | 0.01495 | -0.00377 |
| L, LiPo | 1.2825 | 0.1 | 0.8 | -17.2 | 0.00814 | 0.01423 | 0.01529 | -0.00380 |
| L, Li-ion, no scanner | 1.3050 | -0.6 | 0.8 | -16.6 | 0.00807 | 0.01357 | 0.01491 | -0.00382 |
| L, LiPo, no scanner | 1.2184 | -0.4 | 0.9 | -13.4 | 0.00776 | 0.01384 | 0.01526 | -0.00385 |

Moments are about the center of gravity. Ixz is the tensor element (minus the sum of m x z). Ixy and Iyz are below 0.00013.

Dragon-S's center of gravity lies 22 to 23 mm below its propeller discs in these four cases. It moves only a little when the camera tilts:

| S, Li-ion, standard, 211 g phone | 20 up | level | 30 down | 45 down | 70 down |
|---|---:|---:|---:|---:|---:|
| CG forward (mm) | -0.3 | 0.0 | -0.6 | -1.2 | -2.7 |
| CG down (mm) | -0.8 | 0.5 | 2.6 | 3.4 | 4.4 |
| Ixz (kg m2) | -0.00004 | -0.00003 | 0.00004 | 0.00008 | 0.00015 |

With either pack, with or without the short-range sensors, and with a phone of 187 to 230 g, it stays within 2.9 mm of the middle between the motors, from 70 degrees down to 20 up.

| Where the pack sits | Its center behind the motors' center | Its front end | Mark on the drone | 1 mm of pack moves the CG by |
|---|---:|---:|---|---:|
| S, Li-ion (77 x 70 x 21 mm, flat, the 77 mm across) | 5 mm ahead of it | 40 mm ahead | the rail's two pillars, in front and behind; the thin bar in the deck's window shows its middle, 4 mm left | 0.25 mm |
| S, LiPo (95 x 36 x 30 mm, the 95 mm across) | 5 mm ahead of it | 23 mm ahead | the grip pad, which is as deep as the pack, and the same bar | 0.25 mm |
| L, Li-ion (75 x 65 x 43 mm) | 57.5 mm | 20 mm behind | notches in the plate's sides | 0.32 mm |
| L, LiPo (110 x 36 x 46 mm) | 71 mm | 16 mm behind | two small holes | 0.27 mm |

On Dragon-S, both heavy parts, pack and phone, sit on the line through the center of gravity. So a lighter phone or the other pack shifts it by less than half a millimeter with the camera level, and the places hold with and without the short-range sensors. The pack sits 4 mm left of the middle, because the phone and its cradle are heavier on the right.

Without the scanner, move either Dragon-L pack 2 mm forward. There, a 187 g phone (15 Pro) shifts the CG about 2 mm aft, so the packs can stay on their marks.

### (c) Cradle travel, its drive, and what the lenses see

**What the parts allow: 90 degrees down to 55 degrees up on both drones.** They stay clear up to 57 degrees. At 58 the servo's strap touches the upper cradle tube.

**Drive: direct, 1:1.** The servo sits on the tilt axis and its arm screws straight onto the cradle's hub plate. There is no link and no gear.

**What to use on both drones: 70 degrees down to 50 degrees up, with the cradle 10 degrees down at 1500 us.** So one cradle serves both. KST lists 120 degrees of travel, which can be read as 1000 to 2000 us or as 900 to 2100 us, and I could not find out which. This range is 120 degrees wide, so the servo should reach it either way. The full 90 down stays possible after a bench test. The up limit never goes past 55.

| End of the range | Dragon-S | Dragon-L |
|---|---|---|
| 50 up | It leans 40 degrees at most, so the picture stays level. But beyond a lean of 20 degrees the guard enters the main picture. | It leans 31 degrees at 15 m/s and peaks near 50, so the picture stays level. |
| 70 down | The main lens sees straight below, 2 degrees inside the lower edge of its picture. | The same. |

**How to see the 10 degrees:**

- Before the frame goes on: at 1500 us, the arm points up and 23 degrees toward the nose. Its outer hole then sits 4.4 mm nearer to the nose than the shaft's middle.
- With the frame on: lay the hanger upside down on its flat plate and stand a set square beside the two tubes. The tube near the table should be 6 mm nearer to the nose than the other one. Each millimeter is 1.6 degrees.
- **The shaft's teeth are coarse.** The data sheet of the sister model X08 V6.0 lists 15 teeth, so a tooth is probably 24 degrees. A two-ended arm fits in steps of 12 degrees, because 15 is odd, and a cross in steps of 6. Try the arms in the bag, and enter what is left in the settings. If the servo does stop at 120 degrees, that much is lost at one end of the range.

**Lens fields used:** 72 x 44 degrees for the 24 mm main lens, 106 x 74 for the 13 mm ultra-wide. "In" means how far a part reaches into the picture from its edge.

| Cradle tilt, drone level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| level | clear | clear | clear | clear |
| 30 down | clear | clear | clear | clear |
| 60 down | clear | clear | clear | leg tip 1.2 in |
| 70 down | clear | clear | clear | leg tip 3.7 in |
| 90 down | clear | clear | clear | leg tip 4.8 in |
| 20 up | clear | guard 22.0 in, propeller 17.7 in | clear | propeller 5.3 in |
| 50 up | guard, plate and propeller fill the lower half | the same | propeller 15.5 in | propeller 37 in |
| 55 up | guard, plate and propeller fill the lower half | the same | propeller 19.8 in | propeller 37 in |

| Drone leans nose down, camera held level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| 0 | clear | clear | clear | clear |
| 10 | clear | guard 10.3 in, propeller 6.3 in | clear | clear |
| 15 | clear, by 5.9 | guard 16.1 in, propeller 12.0 in | clear | clear |
| 20 | clear, by 0.5 | guard 22.0 in, propeller 17.7 in | clear | propeller 5.3 in |
| 30 | guard 10.7 in, propeller 7.3 in | guard 33.4 in, propeller 29.4 in | clear | propeller 16.9 in |
| 40 | guard 22.0 in, propeller 18.8 in | guard and propeller 37 in | propeller 5.5 in | propeller 28.7 in |
| 45 | guard and propeller 22 in | guard and propeller 37 in | propeller 10.7 in | propeller 34.0 in |
| 50 | the same | the same | propeller 15.5 in | propeller 37 in |
| **Picture is clean up to** | **20** (guard first, propeller at 23.5) | **1** (guard first, propeller at 4.5) | **35** (propeller) | **15** (propeller) |

Dragon-S's pictures give way sooner in fast flight than in its earlier layout, because the lenses now hang under the guard instead of ahead of it. With the drone level, both pictures are clear from level to 90 degrees down. The ultra-wide one is clear by 1.2 degrees at level and by 0.7 to 1.9 further down.

### (d) Sensors, scanner and other positions (m)

Positions are the middle of each sensor's face. The number is the link board's port.

| Port | Direction (forward, right, down) | Clockwise from the nose | S position | S socket points | S half turn | S turn, clockwise looking out | L position | L socket points | L turn |
|---|---|---:|---|---|---:|---:|---|---|---:|
| 0 nose | 1, 0, 0 | 0 | 0.1021, 0, -0.0140 | up | - | 0 | 0.1371, 0, -0.0095 | up | 0 |
| 1 front right | 0.5, 0.866, 0 | 60 | 0.0992, 0.1048, -0.0160 | down and left | yes | **45** | 0.1175, 0.1260, 0.0225 | up | 0 |
| 2 rear right | -0.5, 0.866, 0 | 120 | -0.1024, 0.1030, -0.0160 | down and left | yes | **45** | -0.1175, 0.1260, 0.0225 | up | 0 |
| 3 tail | -1, 0, 0 | 180 | -0.1021, 0, -0.0140 | up | - | 0 | -0.1611, 0, -0.0388 | up | 0 |
| 4 rear left | -0.5, -0.866, 0 | 240 | -0.0992, -0.1048, -0.0160 | down and left | yes | **45** | -0.1175, -0.1260, 0.0225 | up | 0 |
| 5 front left | 0.5, -0.866, 0 | 300 | 0.1024, -0.1030, -0.0160 | down and left | yes | **45** | 0.1175, -0.1260, 0.0225 | up | 0 |
| 6 upward | 0, 0, -1 | - | -0.0976, 0, -0.0696 | to the nose | - | - | -0.1559, -0.0214, -0.0866 | to the nose | - |

- **An option:** by their maker's data sheet, these seven sensors reach only 0.2 to 0.5 m in daylight and 0.8 to 2 m in the dark. So the scanner is the obstacle sensor, and they are a last-moment net.
- **Turned boards:** Dragon-S's four corner boards hang with the socket down (the half turn), because the guard's lip is right above them and a cable leaving upward would cross the propeller's inlet. Each is then turned by another 45 degrees, clockwise for somebody who looks out with it. Its square field stands on a corner, so neighbors overlap at the horizon. The gap that is left between two neighbors ends about 0.6 m from the sensors on Dragon-S. "Left" in the table is also as seen looking out.
- **View on Dragon-S:** nothing reaches into any of the seven 60 x 60 degree fields, at any cradle tilt, so the firmware needs no masks. The nearest part is the guard, 14 degrees outside the corner sensors' fields and 23 degrees outside those at the nose and the tail. The satellite receiver is 25 degrees outside the upward one's. **On Dragon-L (earlier version):** the propeller tips are 1.1 degrees outside a 74 x 74 degree field at the four corner sensors.
- No sensor board looks down. The flow and range sensor does that.
- **Cables:** S needs 200 mm for port 0, 300 mm for ports 3, 5 and 6, and 400 mm for ports 1, 2 and 4. L needs 200 mm for ports 0, 1 and 5, and 300 mm for the other four. The routes on S, from port 0 to port 6, are about 169, 299, 373, 260, 355, 276 and 260 mm long, with 25 mm of slack. They all start at the deck's nose and go down the front pillar, so that no cable hangs over a ring. A 400 mm cable is long for this kind of bus. If a sensor drops out, lower the bus speed in the link board's firmware first.
- **If you leave the seven sensors off Dragon-S:** the boards, their 14 small screws and the cables go, which saves 10.2 g. Their holders stay, because they are part of the guard and the rail. The pack's place does not change.

| Other positions | S | L |
|---|---|---|
| Scanner, middle of its base | 0, 0, -0.0670 | 0.0110, 0, -0.0834 |
| Axis its head turns about | 0, 0 | - |
| Scan plane, looking all round (27 mm above the base on S; L still shows the earlier 18 mm) | z -0.0940 | z about -0.101 |
| Scanner's cable side, and its zero direction | nose; zero to the left | nose |
| Highest other part, below the scan plane | link board, z -0.0766: 17 mm clear, 13 mm below the window's lower edge | z -0.0945 |
| Cradle tilt axis | -0.0095, -, 0.0660 | 0.1000, -, 0.0625 |
| Main lens, cradle level | 0.0138, 0.0414, 0.0876 | 0.1233, 0.0414, 0.0841 |
| Ultra-wide lens, cradle level | 0.0138, 0.0510, 0.0710 | 0.1233, 0.0510, 0.0675 |
| Satellite receiver | -0.1120, 0, -0.0700 | -0.1440, -0.0020, -0.0885 |
| Flow sensor, looking down | -0.0840, 0, 0.0085 | -0.0985, 0, 0.0195 |
| Stop-switch receiver (size rough) | 0, -0.0800, -0.0170 | - |
| Its antenna, middle | 0, -0.0935, -0.0155, lying fore and aft | - |
| Flight controller | -0.0086, 0, -0.0055 | 0, 0, -0.0200 |
| Link board | 0.0580, 0, -0.0700, flat, parts up | 0.0495, 0, -0.0280, upright, parts to the tail |
| Link board's antenna edge | left | up |
| Link board's edge with ports 0 to 3 and the servo | nose | right |
| Link board's USB edge | right | down, over a window in the plate |

**The scanner is standard on both drones.** On Dragon-S it stands on the rail's deck, and its head turns right above the drone's middle. Three M2 x 6 steel screws with nuts hold it. The three holes' spacing is printed in the scanner's data sheet, but their place in its outline is scaled from the drawing, good to about 0.3 mm. Measure yours before you order the rail.

- **The scanner's circle on Dragon-S is free all the way round,** at every cradle tilt and with both packs. No part of the drone reaches the beam. The link board comes nearest: it ends 17 mm below the beam, 13 degrees under it, at 14 degrees clockwise from the nose and 90 mm away. The satellite receiver ends 21 mm below, 10 degrees under the beam, straight behind and 120 mm away. The data sheet lets the beam lean by up to 2 degrees.
- **For the flight controller's settings:** the scanner's place is x 0, y 0, z -94 mm, and its turn is -90 degrees.
- **The link board's PAIR and RESET buttons stay free,** and so does its USB socket. The end of a pen reaches the buttons from above. The plug of the scanner's cable passes a nylon screw's head by 0.3 mm.

**Dragon-S's flow sensor** sits under the plate's tail, 118 mm above the plane of the feet. It sees straight down behind the phone, with nothing within 27 degrees of straight down at any cradle tilt. Its middle lies 11 mm outside the rear propellers' circles.

**The stop switch's receiver** is an ordinary 2.4 GHz model-radio receiver: RadioMaster RP1 V2 on Dragon-S. No drawing of it was found, so its size is rough: 11 x 16 x 3 mm, with a crossbar antenna up to 60 mm long. On Dragon-S it is taped to a seat between the two left rings, next to the trough for the battery's wires. Its antenna lies fore and aft in a groove at the guard's left edge. The battery's plug is the nearest metal, 29 mm from the antenna and 38 mm from its bare ends. The propellers' reach is 15 mm away, the link board's antenna 92 mm and the satellite receiver 124 mm.

| Receiver | Flight controller, UART6 pads | Wire |
|---|---|---|
| 5 V | 5 V | 28 AWG, 110 mm on S |
| GND | GND | 28 AWG, 110 mm on S |
| TX | RX6 | 28 AWG, 110 mm on S |
| RX | TX6 | 28 AWG, 110 mm on S |

**Wires on Dragon-S that need a length:** the servo's own lead is only about 100 mm long, so it needs a 150 mm extension to the link board. The front motors need all of their 120 mm. The satellite receiver's cable needs about 130 mm to the flight controller, and I found no length in its listing.

### (e) Phone and cradle above the plane of the landing feet (mm)

| Cradle tilt | -90 | -75 | -60 | -45 | **-37** | -30 | -15 | 0 | 15 | 30 | 45 | 55 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dragon-S (15 asked) | 33.5 | 25.0 | 19.0 | 15.8 | **15.4** | 15.7 | 18.6 | 24.2 | 26.3 | 30.6 | 36.9 | 42.1 |
| Dragon-L (20 asked) | 41.0 | 32.6 | 26.6 | 23.5 | **23.1** | 23.4 | 26.3 | 31.7 | 34.1 | 38.4 | 44.7 | 49.9 |

The lowest part is always the cradle, at worst 37 degrees down. The main lens stays 37.2 mm (S) and 44.8 mm (L) up when the camera looks straight down. The rubber balls sag about 1 mm more under the phone. In a hard landing they give further, about 6 mm at 5 g by hand calculation. Dragon-S's hanger and servo end 40.9 mm above the feet.

**How far Dragon-S can lean on its feet before it falls over** (least over both packs, phones of 187 to 230 g and every tilt): 20 degrees forward, 19 over the front right corner, where no leg stands, 36 to 37 to either side, and 36 backward. Its center of gravity is 120 to 130 mm above the ground.

### (f) Areas for the drag estimate (m2)

Outlines of everything but the propellers, drone and phone level. The seven short-range sensors add 0.0002 at most:

| | Front | Side | Top |
|---|---:|---:|---:|
| S, standard, Li-ion pack | 0.0243 | 0.0176 | 0.0258 |
| S, standard, LiPo pack | 0.0254 | 0.0172 | 0.0255 |
| S, standard, Li-ion pack, without phone and tilting cradle | 0.0142 | 0.0162 | 0.0251 |
| S, standard, LiPo pack, without phone and tilting cradle | 0.0153 | 0.0158 | 0.0248 |
| L, whole drone with the scanner | 0.0252 | 0.0191 | 0.0272 |
| L, whole drone without the scanner | 0.0241 | 0.0169 | 0.0271 |
| L, without phone and tilting cradle | 0.0150 | 0.0180 | 0.0250 |
| Phone and tilting cradle alone | 0.0112 | 0.0019 | 0.0028 |

### (g) The phone in the propellers' streams

**Dragon-S:** the phone hangs in the gap between the front and the rear propellers. The table takes each stream as a cylinder of 40 mm radius under its motor, from the blades down to the feet. It says how deep the phone or its cradle reaches into it, and how much of its cross-section that covers.

| Cradle tilt | Each front stream | Each rear stream | Extra thrust to hover, by the 3D tool's rough air model |
|---|---|---|---:|
| level, and up to 20 down or up | free, by 7.6 mm or more | free, by 7.6 mm | 0.3 % at 15 down |
| 30 down | free, by 4.2 mm | free, by 7.6 mm | 1.5 % |
| 45 down | free, by 0.7 mm | free, by 3.3 mm | 3.5 % |
| 50 down | free, by 0.1 mm | free, by 1.2 mm | not run |
| 60 down | touched (0.1 %) | 3.2 mm, 1.7 % | 5.2 % |
| 70 down | free, by 1.0 mm | 7.5 mm, 5.1 % | 6.6 % (front motors 1 % less, rear ones 14 % more) |
| 90 down | free, by 5.6 mm | 13.4 mm, 10.5 % | 7.9 % |
| 50 up | free, by 0.1 mm | free, by 1.2 mm | 3.6 % |

- **If the streams are wider:** with 46 mm, a little more than the propeller itself, up to 2.3 % of a front stream is covered at 45 degrees down and 2.8 % at 60. The rear ones have 0.6 % at 45, 5.6 % at 60 and 9.0 % at 70. The camera can still look 20 degrees up or down without touching any stream.
- **What it costs, by hand:** a covered part of a stream costs about 1.1 to 1.5 times its share in thrust. So 70 degrees down costs each rear propeller 6 to 8 %.
- **How sure:** the depths are measured on the model. The thrust figures are rough, good to about a third. In the tool's model the drone hovers at every tilt, leaning by less than 4 degrees. In the earlier layout, the phone covered 22 to 67 % of each front propeller's circle, and it did not lift beyond 40 degrees. Nothing here has been measured on a motor.
- **A cheap check on the motor test rig:** cut a board of 150 x 72 x 8 mm, about the phone's size, and fix it to the same arm of the rig as the motor, so that the scale feels the push on the board too. Put it where the phone hangs under a rear propeller when the camera looks 70 degrees down. Its middle is 104 mm below the blades and 68 mm to the side of the motor's axis. Its long edges run past the motor, one end reaches 21 mm beyond the axis, and the long edge nearest to the motor is 12 mm lower than the middle. Compare the thrust at the same power with and without the board. I expect 6 to 14 % less. If it is more than 20 %, limit the cradle to 60 degrees down.

**Dragon-L (earlier version):** the phone hangs ahead of the front propellers' middle and covers part of their circles, as seen from above.

| Cradle tilt | L: part of each front circle covered | L: front thrust lost, by hand |
|---|---:|---:|
| level | 6 % | 2 to 3 % |
| 15 down or up | 9 % | 4 to 5 % |
| 30 down or up | 12 % | 3 to 7 % |
| 45 down | 15 % | 7 to 9 % |
| 60 down | 17 % | about 13 % |
| 70 down | 17 % | 15 to 16 % |
| 50 up | 15 % | 9 to 10 % |

## 3. Checks done on the model

**No parts overlap:** checked with every part in place and through the whole tilt travel, on Dragon-S with both packs. The order of assembly was checked too: every part can go in at its step.

| Least distance | S | L |
|---|---|---|
| Propeller to its guard ring | 1.8 mm (the ring is meant to fit this closely) | open propellers |
| Propeller to the nearest other part | 4.3 mm, the Li-ion pack's straps, just above the tips and behind the ring's lip; with the LiPo 4.8 mm, top rail | 9.3 mm, rear posts |
| Propeller circle to propeller circle | 18.8 mm side by side, 54.8 mm front to rear | 36.7 mm |
| Propeller to phone and cradle, any tilt | 42.5 mm | 44 mm |
| Tilting cradle to the legs, any tilt | 23.3 mm | 20.8 mm |
| Tilting cradle to the rubber balls, and to the loose screws that are meant to catch the phone if a ball tears | 5.5 mm | 5.5 mm |
| Tilting cradle to its own upper plate | 14.8 mm | 14.8 mm |
| Tilting cradle to the rest of the airframe | 18.9 mm, base plate | 17.7 mm |
| Satellite receiver to the phone | **132 mm** from 70 down to 50 up (150 asked) | 255 mm |
| Link board's antenna to the nearest metal, carbon or battery | 23 mm, battery | 16 mm |
| Stop-switch antenna to the nearest metal, carbon or battery | 29 mm | - |
| Share of each front propeller's circle with a part above it | Li-ion pack 2.3 % left and 0.9 % right, link board 7.5 %, 44 mm above the blades, all together 10.0 and 8.5 %; with the LiPo 7.7 and 7.5 %. The rear circles are free | - |

**Strength, as estimates for one part at a time.** The factor is strength divided by stress.

| Check | Load | Factor (asked) | Bend (allowed) |
|---|---|---|---|
| S guard, knock on the front right ring, the weakest place | 60 N inward | 1.67 (1.5) | 2.32 mm (6) |
| S guard, hard landing on a corner leg at 5 g | 21.1 N up and 10.3 N aside | 1.80 (1.5) | 2.68 mm (6) |
| S guard, the same on the right leg | 21.1 N up and 10.3 N aside | 1.70 (1.5) | 3.62 mm (6) |
| S top rail with pack, scanner, link board and tail, hard landing at 5 g | 5 g down and 2.5 g aside | 7.23 (2) | 0.75 mm (3) |
| S top rail, sudden stop at 5 g | 5 g forward | 4.91 (2) | 0.37 mm (3) |
| S top rail, turned over, the pack hanging in its straps at 5 g | 5 g upward | 4.79 (2) | 1.29 mm (3) |
| L arm, landing on two legs at 5 g | 33.5 N up and 17 N aside | 3.11 (2) | 4.44 mm (6) |
| L arm, full thrust | 25 N | 4.50 (3) | 1.59 mm (4) |
| L foot, leg socket in that landing | 33.5 N up and 17 N aside | 4.81 (2) | 0.20 mm (1.5) |
| Cradle hanger at 5 g | 12.3 N down and 6.2 N aside | 4.54 (2) | 2.94 mm (3) |
| Cradle jaw, clamped | 20 N from the thumbscrew, 4.8 N from each ring, 5 N pull | 2.89 (2) | 1.37 mm (1.5) |
| Cradle frame, clamped | 20 N from the thumbscrew, 4.8 N from each ring, 5 N pull | 2.15 (2) | 1.15 mm (1.5) |

**The guard's landing in other directions,** checked on a slightly earlier shape: a corner leg pushed outward 1.68, backward or forward along the drone 1.58 or better, inward 4.21; the right leg pushed outward 2.02 and the other way along the drone 1.77. All are above the 1.5 asked. These checks look at the guard alone. The carbon plate it is screwed to carries part of the load: by my own estimate, the guard's corner then sees only 34 to 56 % of the stress. So the screws between the two matter.

These checks leave out fatigue, cold, print direction, crashes and vibration. The guard should keep fingers out of the propellers from the side, but it is open above and below.

**What the newer parts are meant to do:**

- **Pillars of the top rail:** hold the pack in front and behind, and carry the deck above it, so the scanner and the link board don't rest on the pack. The two straps hold the pack down.
- **Trough between the two left rings, with its hook-and-loop tie:** keeps the battery's plug, the spare wire and the balance plug beside the rings. A wire needs about 65 mm of free length to reach a propeller there, and the tie is meant to leave less than 50.
- **Thicker lip at the guard's front right:** spreads a knock at the one corner that has no leg to brace it.
- **Washers under the heads and nuts that press on printed nylon:** spread the load, so the clamp doesn't fade as the nylon creeps. A bare M3 head at 0.6 N m presses with about 59 MPa, and PA12 gives way near 48. With a 7 mm washer it is about 33 MPa, and 22 MPa at 0.4 N m, the torque to use. On Dragon-S, the motor screws bear on carbon.
- **Two silicone rings on the cradle:** a second hold for the phone. They are meant to keep it clamped if the thumbscrew works loose. Together they pull about 10 N on a 150 mm phone and about 6 N on a 146.6 mm one (iPhone 15 Pro), by hand calculation.
- **Ties for the battery wires on Dragon-L:** keep both wires and the balance plug out of the propellers' reach.
- **Tight straps on Dragon-S:** the Li-ion pack's straps pass 4.3 mm above the front propellers' tips. A loose end there could reach a blade, so tuck both ends in.

## 4. Parts to have made

Prices are **my own rough estimates, not quotes**. The low end is an overseas hobby service, the high end a one-off from a US shop. The one real price I found is $53.42 for a single 85 x 83 x 1 mm carbon part at SendCutSend. Upload the files for real quotes.

### Dragon-S, about $135 to $495

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Base plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 27.5 | $30 to $100 | `plates_dxf/base_plate.dxf` |
| Guard frame | PA12 | MJF or SLS | 1 | 89.9 | $43 to $152 | `prints/guard.stl`, `.step` |
| Top rail | PA12 | MJF or SLS | 1 | 19.5 | $11 to $41 | `prints/rail.stl`, `.step` |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 12.7 | $8 to $30 | `prints/hanger.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 10.2 | $7 to $26 | `prints/cradle_frame.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 6.1 | $5 to $20 | `prints/cradle_jaw.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.6 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 0.7 | $3 to $11 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $12 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.8 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Carbon tube (5 mm outside, 3 mm inside, 134 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 2.6 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm | cut with scissors | 1 | 0.8 | $2 | |

### Dragon-L, about $195 to $750

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Arm | Carbon fiber plate, 0/90 weave | 5 mm plate, CNC router or waterjet | 4 | 20.2 | $12 to $45 | `plates_dxf/arm.dxf` |
| Bottom plate | Carbon fiber plate, 0/90 weave | 2.5 mm plate, CNC router or waterjet | 1 | 38.1 | $25 to $90 | `plates_dxf/bottom_plate.dxf` |
| Top plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 20.1 | $18 to $75 | `plates_dxf/top_plate.dxf` |
| Clamp plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 7.8 | $10 to $55 | `plates_dxf/clamp_plate.dxf` |
| Motor foot | PA12 | MJF or SLS | 4 | 5.8 | $5 to $19 | `prints/foot.stl`, `.step` |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 12.7 | $8 to $30 | `prints/hanger.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 9.7 | $7 to $25 | `prints/cradle_frame.stl`, `.step` |
| Sky mast | PA12 | MJF or SLS | 1 | 7.3 | $6 to $22 | `prints/sky_mast.stl`, `.step` |
| Scanner plate | PA12 | MJF or SLS | 1 | 6.6 | $5 to $21 | `prints/lidar_plate.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 5.3 | $5 to $18 | `prints/cradle_jaw.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Link bracket | PA12 | MJF or SLS | 1 | 3.5 | $4 to $16 | `prints/link_bracket.stl`, `.step` |
| Nose pod | PA12 | MJF or SLS | 1 | 1.4 | $3 to $12 | `prints/nose_pod.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.8 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 1.0 | $3 to $12 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $12 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.8 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Carbon tube (8 mm outside, 6 mm inside, 124 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 4.2 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm | cut with scissors | 1 | 3.4 | $2 | |

The cradle ($40 to $150) is in both sums, but you need only one. **Both drones with one cradle: about $295 to $1,100.** The sums leave out shipping and the carbon tubes. The high end would take most of the whole budget for both drones, so get quotes for one combined order.

- **Plates:** outlines are at finished size, all on one layer (`CUT`), with no engraving. The cutter allows for its own tool. Ask for 0/90 weave with the fibers along the long side, and for sealed or sanded edges.
- **PA12 prints:** MJF or SLS, standard finish, black or dyed. No supports and no special direction. The 1.4 and 1.7 mm holes are pilots for M1.6 and M2 screws, which cut their own thread. The hanger and Dragon-L's sky mast each have one tiny spot that is only about 0.5 mm thick, and Dragon-S's guard has a few crevices of about 0.5 mm, so a service may flag them.
- **Soft prints:** TPU of about 90A.

## 5. Screws and standoffs to buy

Counts are exact and include one cradle in each column. Buy about 20 % spare.

| Fastener | Dragon-S | Dragon-L |
|---|---:|---:|
| M1.6 x 4 socket-head screw, 3 mm head, for the short-range sensors only | 14 | 14 |
| M2 hex nut | 7 | - |
| M2 nylon hex nut | 4 | 4 |
| M2 x 12 button-head screw, class 10.9 | 4 | - |
| M2 x 6 button-head screw, class 10.9 | 5 | 2 |
| M2 x 8 button-head screw, class 10.9 | 41 | 2 |
| M2 x 8 nylon pan-head screw | 4 | 4 |
| M3 clearance spacer, aluminum, 5 x 7 mm | - | 3 |
| M3 hex nut | 1 | 5 |
| M3 nylon hex nut | 2 | 2 |
| M3 nylon-insert locknut | 5 | 12 |
| M3 round aluminum spacer without thread, 6 mm outside, 4 mm long | 4 | - |
| M3 x 10 button-head screw, class 10.9 | 2 | 6 |
| M3 x 12 button-head screw, class 10.9 | 2 | 18 |
| M3 x 16 button-head screw, class 10.9 | 2 | 7 |
| M3 x 25 nylon button-head screw with one nylon nut and a 9 mm washer | 2 | 2 |
| M3 x 30 thumbscrew with a 10 mm knurled plastic head | 1 | 1 |
| M3 x 35 aluminum standoff, female threads, 5 mm round | - | 11 |
| M3 x 35 button-head screw, class 10.9 | - | 4 |
| M3 x 8 button-head screw, class 10.9 | 1 | 15 |
| Prop nut | - | 4 |
| Shim washers 3 x 4.5 x 0.5 mm, two together | 1 | 1 |

## 6. Other bought parts

### Dragon-S

| Item | Qty | Each (g) |
|---|---:|---:|
| iPhone Pro (no case; 187 to 211 g fits) | 1 | 211.0 |
| Battery (4S1P 18650 Li-ion, 77 x 70 x 21 mm, XT30) | 1 | 208.0 |
| Motor (EMAX ECO II 2004, propeller held by two M2 screws) | 4 | 18.0 |
| Scanning distance sensor (LDROBOT STL-27L, with its cable) | 1 | 46.0 |
| Flight controller (All-in-one flight controller and 4-in-1 speed controller, 33 x 33 mm, M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Link board (Dragon Link circuit board, 42 x 44 mm, four M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Tilt servo (KST X08H Plus digital servo, 8 mm thick, with its arm and screws) | 1 | 9.5 |
| Propeller (90 mm three-blade ducted propeller for two M2 screws, two of each direction) | 4 | 2.3 |
| Option: short-range obstacle sensor (board, 13 x 11 x 1 mm, with a VL53L7CX and a 4-pin JST-SH side socket) | 7 | 1.2 |
| Satellite receiver (HGLRC M100-5883) | 1 | 7.7 |
| Battery lead (XT30 with a short lead) | 1 | 6.0 |
| Remote ID module (Remote ID broadcast module, about 30 x 20 x 8 mm) | 1 | 5.0 |
| Battery strap (Hook-and-loop battery strap, 12 mm wide, 300 mm long, rubber-lined) | 2 | 1.6 |
| Capacitor (Low-ESR capacitor, 35 V, 470 uF, 10 x 16 mm) | 1 | 3.0 |
| Damper ball (Silicone gimbal damper ball, about 11 mm, 6 mm neck, about 0.55 N/mm) | 4 | 0.6 |
| Stop-switch receiver (RadioMaster RP1 V2, 2.4 GHz ExpressLRS; size rough) | 1 | 2.2 |
| Flow and range sensor (MicoAir MTF-02P) | 1 | 1.5 |
| Receiver antenna (2.4 GHz T antenna on a 65 mm lead, comes with the receiver) | 1 | 0.5 |
| Servo arm | 1 | 0.4 |
| Bearing (MR63ZZ ball bearing, 3 x 6 x 2.5 mm) | 1 | 0.3 |
| Silicone pad (Self-adhesive silicone bumper, 8 mm across, 2 mm thick) | 2 | 0.1 |
| Safety ring (Silicone O-ring, 13 mm inside, 1.5 mm thick, 70 Shore A) | 2 | 0.1 |

### Dragon-L

| Item | Qty | Each (g) |
|---|---:|---:|
| Battery (6S1P 21700 Li-ion, 75 x 65 x 43 mm, XT60) | 1 | 434.0 |
| Motor (EMAX ECO II 2807) | 4 | 54.0 |
| iPhone Pro (no case; 187 to 211 g fits) | 1 | 211.0 |
| Scanning distance sensor (LDROBOT STL-27L scanning distance sensor (LD19 and STL-19P share its body)) | 1 | 46.0 |
| Propeller (177.8 mm three-blade propeller, two of each direction) | 4 | 6.0 |
| Flight stack (30.5 mm flight stack: 4-in-1 speed controller 55 A, 6S, with a 37 mm flight controller) | 1 | 24.0 |
| Battery lead (XT60 with a short lead) | 1 | 14.0 |
| Link board (Dragon Link circuit board, 42 x 44 mm, four M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Tilt servo (KST X08H Plus digital servo, 8 mm thick, with its arm and screws) | 1 | 9.5 |
| Obstacle sensor (Obstacle sensor board, 13 x 11 x 1 mm, with a VL53L7CX and a 4-pin JST-SH side socket) | 7 | 1.2 |
| Flow and range sensor (MicoAir MTF-01P) | 1 | 8.0 |
| Satellite receiver (Matek SAM-M10Q) | 1 | 7.5 |
| Battery strap (Hook-and-loop battery strap, 16 mm wide, 250 mm long, rubber-lined) | 2 | 3.6 |
| Capacitor (Low-ESR capacitor, 35 V, 1000 uF, 12.5 x 20 mm) | 1 | 5.0 |
| Remote ID module (Remote ID broadcast module, about 30 x 20 x 8 mm) | 1 | 5.0 |
| Damper ball (Silicone gimbal damper ball, about 11 mm, 6 mm neck, about 0.55 N/mm) | 4 | 0.6 |
| Servo arm | 1 | 0.4 |
| Bearing (MR63ZZ ball bearing, 3 x 6 x 2.5 mm) | 1 | 0.3 |
| Silicone pad (Self-adhesive silicone bumper, 8 mm across, 2 mm thick) | 2 | 0.1 |

Also needed: sensor cables as in 2(d) if you fit the short-range sensors, slow epoxy, flexible glue, medium threadlocker, foam tape, a 150 mm servo extension lead and a hook-and-loop cable tie (S), silicone wire (16 AWG for S's battery lead, 12 AWG for L's, 28 AWG for the stop switch's receiver), solder, cable ties 2 mm wide, a balance charger, a battery bag that is meant to resist fire, and a current limiter for the first power-up. The second packs are a 4S 1800 mAh LiPo (S, 205 g) and a 6S 2200 mAh LiPo (L, 349 g).

## 7. Order of assembly

The `Build it` tab shows each step moving, with notes. Keep the propellers off until the bench test has passed.

### Dragon-S

1. Press the bearing screw's nut into the hanger
2. Set the servo to its middle
3. Strap the servo into the hanger
4. Push the arm onto the servo
5. Glue the two tubes into the frame
6. Press in the bearing and the clamp nut
7. Glue in the soft pads
8. Slide the frame over the servo's arm
9. Close the bearing side
10. Load the upper plate
11. Hang it on the four rubber balls
12. Stick the nut bar on the base plate
13. Set the guard on the base plate
14. Screw in the four motors
15. Screw the guard to the plate
16. Glue in the legs
17. Stick the flow sensor under the tail
18. Solder the wires to the flight controller
19. Set the flight controller in the middle
20. Tape in the stop switch's receiver
21. Screw the six sensors into the guard (option)
22. Fit the small parts on the top rail
23. Mount the link board on the deck
24. Put the scanner on the deck
25. Screw the rail on the plate
26. Connect the sensors
27. Hang the cradle under the middle
28. Test it with the propellers off
29. Screw on the propellers
30. Put the phone in
31. Strap on the battery
32. Check the balance
33. Check these before you fly

### Dragon-L

1. Press the bearing screw's nut into the hanger
2. Set the servo to its middle
3. Strap the servo into the hanger
4. Push the arm onto the servo
5. Glue the two tubes into the frame
6. Press in the bearing and the clamp nut
7. Glue in the soft pads
8. Slide the frame over the servo's arm
9. Close the bearing side
10. Load the upper plate
11. Hang it on the four rubber balls
12. Clamp the arms between the plates
13. Screw a motor and a foot to each arm
14. Glue in the legs
15. Stick the nut bar on the bottom plate
16. Add the three tail posts
17. Stick the flow sensor under the tail
18. Solder the battery lead and the capacitor
19. Lower the electronics stack on
20. Stand the link board up in front
21. Fit the nose sensor
22. Screw the four side sensors on
23. Thread the straps and stick on the grip pad
24. Build the scanner stand on the top plate
25. Connect the sensors
26. Close it with the top plate
27. Fit the parts on the mast
28. Hang the cradle under the nose
29. Test it with the propellers off
30. Screw on the propellers
31. Put the phone in
32. Strap on the battery
33. Check the balance

### Moving the cradle from Dragon-S to Dragon-L

The cradle is built once, with Dragon-S. Nothing in it is glued to a drone. To move it, undo this:

1. The battery: its plug, then the two straps, and slide the pack out to the left.
2. The phone: take off the two rings and open the thumbscrew.
3. The servo's plug, at its extension lead, and the tie that holds the cable. The extension stays with Dragon-S.
4. The two front M3 x 12 screws, from above, through the two slots in the battery's floor. Use a long 2 mm key that leans about 6 degrees outward and a little toward the nose, past the deck.
5. The two rear M3 x 16 screws, from below, with a 100 mm long 2 mm hex key through the small holes in the cradle's lower plate. They stay in the cradle. Their nuts stay on the drone, in the nut bar.
6. Lower the cradle until its two loose safety screws are out of the plate. The four 4 mm spacers stay with Dragon-S.

It goes onto Dragon-L in the reverse order, without spacers. The same rear screws then end 6.5 mm above their nuts, so lead no cable over them. Dragon-L needs its own nose sensor's frame, nut bar with two locknuts, and two M3 x 12 screws, which are in its lists. Enter the same servo correction in Dragon-L's settings, and repeat the bench test with the propellers off. Dragon-S would still balance without the cradle and the phone, but it cannot do its job meanwhile.

### Checks before flying

- **Before each flight:** the battery wires and the balance plug lie under their tie (on S in the trough on the left), both straps are tight with their loose ends tucked in, both silicone rings are on, the scanner's window is clean, and the stop switch answers.
- **Before the first flight of each day:** try every motor screw with the key, and every propeller screw (S) or propeller nut (L). None of them may turn.
- **Now and then:** the cradle's four M3 screws, and the two of Dragon-L's mast, press on printed nylon without washers. They sit in locknuts, so tighten them only until they are snug, about 0.3 N m.

## 8. Where the design misses what was asked

| Asked | Got | Why |
|---|---|---|
| S take-off mass 742 g, L 1,350 g | 826 g and 1,369 g | See 2(a) |
| S at 825 g or less | 826.1 g | The satellite receiver stands on a post, 1.1 g heavier than a low tail |
| Cradle 26 to 30 g | 50.7 g | The hanger has to stay stiff behind the balls, and the phone is held at both ends and by two rings |
| S guard with plate 95 g | 117.4 g | The guard also holds the legs, six sensor seats, the trough for the battery's wires and the receiver's antenna |
| Height about 150 mm | S 228 mm, L 225 mm (249 with the scanner) | The legs must keep the phone off the ground at every tilt, and the scanner stands on top |
| S footprint 216 x 216 mm | 221 x 253 mm | The front and the rear propellers stand 144 mm apart, so the phone fits between their streams |
| S satellite receiver 150 mm from the phone | 132 mm | The phone now hangs under the middle. To reach 150 mm, the receiver would have to stand in the scanner's beam |
| S legs at all four corners | three corners and the right side | A front right leg would stand in the ultra-wide picture. The drone falls over that corner at 19 degrees |
| L up-travel close to 60 degrees | 55 | The servo's strap meets the upper cradle tube at 58 |
| 145 degrees of travel | 120 used | The servo's limit, see 2(c) |
| S ultra-wide picture held level while the drone leans | clean only up to 1 degree | The guard is above the lens. The main picture is clean up to 20 degrees |

## 9. Check before you order

- **Scanner:** the place of its three screw holes is scaled from the maker's drawing. Measure the real part before you order `rail` (S): the two ears beside the cable 46.8 mm apart, the third 31.9 mm behind the line between them.
- **Servo:** the screw lugs' position is an assumption. Measure yours.
- **Phone corners:** a 14 mm corner radius is assumed, and the jaws hold only there. Print the outline at full size and lay your phone on it.
- **Rubber balls:** 0.55 N/mm each is assumed. That gives a bounce of about 12 Hz with the hanger's own bend. Stiffer balls raise it.
- **L bottom plate:** 2.5 mm carbon is less common than 2 or 3 mm. A 3 mm plate has not been checked in the model.
- **Stop-switch receivers:** their sizes and antenna lengths are rough. Measure them before you order the guard (S), which holds the antenna.
- **Pack sizes:** Dragon-S's bay is 72.4 mm long, for a pack up to 71 mm front to back, and its straps hold one from 21 to 31 mm high. Measure your pack before you order `rail`. The Dragon-L plate fits a pack of the listed width.
- **Compass on Dragon-S:** the phone's magnets hang 132 mm or more from the satellite receiver with its compass. With the motors off and the phone in, tilt the cradle through its travel and watch the heading. If it moves by more than about 5 degrees, tell the flight software not to rely on the compass alone.
- **Not reachable from this session:** `www.waveshare.com`, `www.kst-servo-shop.de`, `kstservos.com`, `sendcutsend.com` and `all3dp.com`. They would have to be allowed in the session's network settings to check the points above and the prices.

## 10. Sources

- Servo: [KST X08H Plus data sheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X08H_Plus_V6.0_Technical_Specifcation_2c0e6b3f-2790-48ed-af3e-f073ece7d97a.pdf?v=1739340129), [Hyperflight](https://www.hyperflight.co.uk/products.asp?code=KST-X08H-PLUS&name=kst-x08h-plus-servo-5-3kg-cm-0-09s-9-0g-8mm), [Rotorama](https://www.rotorama.com/product/kst-x08h-plus-9-5g-0-09s-5-3kg)
- Servo's own lead, about 100 mm: [BuddyRC](https://www.buddyrc.com/products/kst-x08h-plus-digital-servo-8-4v-0-09s-5-3kg-cm-73oz-in), [servodatabase](https://servodatabase.com/servo/kst/x08h-plus)
- Dragon-S's motor leads, 24 AWG, 120 mm: [EMAX manual at Rotorama](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf), [Baltic Drones](https://balticdrones.eu/products/motor-emax-ecoii-2004-3000kv)
- Servo's sister model with 15 teeth: [KST X08 V6.0 data sheet](https://cdn.shopify.com/s/files/1/0759/8009/files/X08_V6.0.pdf)
- Stop-switch receiver: [RadioMaster RP1 V2 at GetFPV](https://www.getfpv.com/radios/radio-accessories/radiomaster-rp1-v2-expresslrs-2-4ghz-nano-receiver-w-65mm-ufl-t-antenna.html)
- Phone sizes: [Apple](https://support.apple.com/en-us/121031)
- Scanner: [RobotShop](https://robotshop.com/products/ldrobot-dtof-lidar-stl-27l), [manual](https://cdn.robotshop.com/media/L/Ldr/RB-Ldr-10/pdf/ldrobot-dtof-lidar-stl-27l-manual.pdf), [data sheet](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf)
- 300 mm sensor cable: [Adafruit 5384](https://www.adafruit.com/products/5384), [Pololu 5521](https://www.pololu.com/product/5521). 400 mm: [Adafruit 5385](https://www.adafruit.com/products/5385), [The Pi Hut](https://thepihut.com/products/stemma-qt-qwiic-jst-sh-4-pin-cable-400mm-long)
- Carbon price example and stocked thicknesses, seen only as a search summary: [SendCutSend](https://sendcutsend.com/materials/carbon-fiber/)
