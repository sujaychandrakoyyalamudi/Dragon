# Dragon airframes: CAD, parts and numbers

Two camera drones that carry an iPhone Pro in a tilting cradle: **Dragon-S** (small, guarded propellers) and **Dragon-L** (7-inch propellers, for wind). Nothing here has been built or flown. Every number comes from the CAD model, and every strength result is an estimate. Someone qualified should check these files before you order parts or fly.

**State:** Dragon-S is built first, and its rows, files and pictures are up to date. Its standard build has the scanner on top. The seven short-range sensors are an option. Dragon-L's still show its earlier version, with the battery on top. That changes next.

**Open problem on Dragon-S, to settle before you order parts:** the phone hangs in the streams of the two front propellers. When it looks steeply down it may cost them more than half of their thrust. See 2(g).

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

**Frame.** Dragon-S: one 2 mm carbon plate under a printed four-ring guard. The battery stands in a printed tray under the plate's rear, between the streams of the two rear propellers. A printed rail on top carries the link board, the scanner above it, and the mast. Dragon-L: four 5 mm carbon arms clamped between a 2.5 mm bottom plate and a 2 mm clamp plate, with a 2 mm top plate on aluminum standoffs. The legs are carbon tubes. The cradle is the same unit on both. It is built once, with Dragon-S, and moves over with four screws (see section 7).

| | Dragon-S | Dragon-L |
|---|---|---|
| Overall size, width x length x height | 221 x 244 x 221 mm | 331 x 352 x 249 mm with the scanner, 225 mm high without |
| Circles the propellers sweep | inside the guard | 390 x 390 mm |
| Motors, from the center | 54 mm ahead/behind and 54 mm aside | 106 mm and 106 mm |
| Take-off mass, Li-ion pack | 841 g, 852 g with the short-range sensors | 1,369 g (1,305 g without the scanner) |
| Take-off mass, LiPo pack | 837 g, 847 g with the short-range sensors | 1,283 g (1,218 g without the scanner) |

## 2. Numbers for the simulator, the firmware and the app

Body axes: x forward, y right, z down. The origin is the center of the four motors at the height of the main plate's top face. The propeller discs are at z = -0.0226 m (S) and -0.0310 m (L).

### (a) Mass, line by line (g)

| Item | S planned | S in CAD | L planned | L in CAD |
|---|---:|---:|---:|---:|
| Frame: plates, guard or feet, battery tray, rail, mast, brackets, standoffs | 110 | **142.1** | 215 | 193.8 |
| Legs with tips | 12 | 12.9 | 25 | 21.0 |
| Flight and speed controller | 10 | 10.0 | 24 | 24.0 |
| Satellite receiver | 7.7 | 7.7 | 10.5 | 7.5 |
| Flow and range sensor | 1.5 | 1.5 | 8 | 8.0 |
| Link board | 10 | 10.0 | 10 | 10.0 |
| Seven short-range sensors with screws and part of each cable: an option on S, in the total on L | 18 | (10.2) | 18 | 10.2 |
| Tilt servo with its arm | 9.5 | 9.9 | 9.5 | 9.9 |
| Cradle without servo and phone (L: with its plate or boom) | 26 | **50.1** | 45 | 48.5 |
| Scanner and its stand | - | **50.9** | 57 | 64.0 |
| Remote ID module | 5 | 5.0 | 5 | 5.0 |
| Stop-switch receiver with antenna | - | 2.7 | - | - |
| Wiring (CAD: the capacitor only) | 10 | 3.0 | 15 | 5.0 |
| Battery lead, straps, screws and nuts | 17 | **32.6** | 20 | **68.0** |
| Small parts (CAD: the grip pad only) | 5 | 0.6 | 5 | 3.4 |
| Motors | 72 | 72.0 | 216 | 216.0 |
| Propellers with their screws or nuts | 9.2 | 11.3 | 22 | 29.6 |
| Phone | 211 | 211.0 | 211 | 211.0 |
| Li-ion pack | 208 | 208.0 | 434 | 434.0 |
| **Total with the Li-ion pack** | **742** | **841** | **1,350** | **1,369** |
| LiPo pack instead | 205 | 205.0 | 349 | 349.0 |
| **Total with the LiPo pack** | **739** | **837** | **1,265** | **1,283** |

Wires, the rest of the sensor cables, glue and tape are not drawn. Expect about 15 to 20 g more on the scale, on either drone.

**Dragon-S is 99 g over the plan.** The scanner with its stand, which the plan left out, adds 50.9 g, the frame 32.1 g, the cradle 24.1 g, the screws, lead and straps 15.6 g, and the stop switch's receiver 2.7 g. The short-range sensors that stay off, and lines that are not fully drawn, take 26 g off again. Its heaviest structural items:

| Item | Mass | Lighter version | Would it still pass? |
|---|---:|---|---|
| 1. Guard frame | 81.4 g | ring walls 1.4 mm instead of 1.6: 4.8 g less | **Yes, as an estimate:** 2.06 for the knock and 1.78 for the hard landing, both against 1.5. I kept 1.6 mm. In that knock the thinner ring bends 1.2 mm toward a propeller that is 1.8 mm away, the present one 0.9 mm. |
| 2. Base plate | 26.1 g | 1.5 mm instead of 2: 6.5 g less | **Not known.** No stress check covers this plate. It would keep about 42 % of its stiffness in bending. |
| 3. Battery tray | 14.6 g | walls 1.5 mm instead of 1.6: 0.7 g less | **No.** The knock from below fails at 1.97 against 2. |
| 4. Legs with tips | 12.9 g | 10 mm shorter: 0.8 g less | **Strong enough, but too short.** The phone's ground clearance would drop from 17.4 to 7.4 mm, below the 15 mm asked for. |

Next come the cradle's hanger (12.7 g) and the top rail (11.3 g). The hanger already bends 2.94 mm of the 3 mm allowed, so it cannot get lighter.

### (b) Center of gravity and inertia, phone level

| Case | Mass (kg) | CG forward (mm) | right | down | Ixx roll (kg m2) | Iyy pitch | Izz yaw | Ixz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| S, Li-ion: standard | 0.8414 | 0.7 | 1.5 | 20.9 | 0.00313 | 0.00450 | 0.00414 | -0.00039 |
| S, LiPo: standard | 0.8372 | 0.7 | 1.5 | 20.0 | 0.00303 | 0.00447 | 0.00422 | -0.00043 |
| S, Li-ion, with the short-range sensors | 0.8516 | 0.4 | 1.5 | 20.4 | 0.00321 | 0.00462 | 0.00430 | -0.00042 |
| S, LiPo, with the short-range sensors | 0.8475 | 0.3 | 1.5 | 19.4 | 0.00312 | 0.00459 | 0.00438 | -0.00046 |
| L, Li-ion | 1.3690 | -0.1 | 0.8 | -20.0 | 0.00843 | 0.01393 | 0.01495 | -0.00377 |
| L, LiPo | 1.2825 | 0.1 | 0.8 | -17.2 | 0.00814 | 0.01423 | 0.01529 | -0.00380 |
| L, Li-ion, no scanner | 1.3050 | -0.6 | 0.8 | -16.6 | 0.00807 | 0.01357 | 0.01491 | -0.00382 |
| L, LiPo, no scanner | 1.2184 | -0.4 | 0.9 | -13.4 | 0.00776 | 0.01384 | 0.01526 | -0.00385 |

Moments are about the center of gravity. Ixz is the tensor element (minus the sum of m x z). Ixy and Iyz are below 0.00013.

Dragon-S's center of gravity lies 42 to 44 mm below its propeller discs in these four cases.

| Where the pack sits | Its center behind the motors' center | Its front end | Mark on the drone | 1 mm of pack moves the CG by |
|---|---:|---:|---|---:|
| S, Li-ion (77 x 70 x 21 mm, on its long edge) | 51 mm | 12.5 mm behind | rear end at the line beside "PACK END" on the Li-ion tray | 0.25 mm |
| S, LiPo (95 x 36 x 30 mm, on its long edge) | 52 mm | 4.5 mm behind | the same line on the LiPo tray | 0.25 mm |
| L, Li-ion (75 x 65 x 43 mm) | 57.5 mm | 20 mm behind | notches in the plate's sides | 0.32 mm |
| L, LiPo (110 x 36 x 46 mm) | 71 mm | 16 mm behind | two small holes | 0.27 mm |

The Dragon-S tray comes in two sizes, one for each pack. Its marks hold with and without the short-range sensors. They need the scanner in place: without it, the CG would move about 2 mm aft.

Without the scanner, move either Dragon-L pack 2 mm forward. A 187 g phone (15 Pro) shifts the CG about 2 mm aft on both drones, so the packs can stay on their marks.

### (c) Cradle travel, its drive, and what the lenses see

**What the parts allow: 90 degrees down to 55 degrees up on both drones.** They stay clear up to 57 degrees. At 58 the servo's strap touches the upper cradle tube.

**Drive: direct, 1:1.** The servo sits on the tilt axis and its arm screws straight onto the cradle's hub plate. There is no link and no gear.

**What to use on both drones: 70 degrees down to 50 degrees up, with the cradle 10 degrees down at 1500 us.** So one cradle serves both. KST lists 120 degrees of travel, which can be read as 1000 to 2000 us or as 900 to 2100 us, and I could not find out which. This range is 120 degrees wide, so the servo should reach it either way. The full 90 down stays possible after a bench test. The up limit never goes past 55.

| End of the range | Dragon-S | Dragon-L |
|---|---|---|
| 50 up | It leans 40 degrees at most, so the picture stays level. | It leans 31 degrees at 15 m/s and peaks near 50, so the picture stays level. |
| 70 down | The main lens sees straight below, 2 degrees inside the lower edge of its picture. | The same. |

**How to see the 10 degrees:**

- Before the frame goes on: at 1500 us, the arm points up and 23 degrees toward the nose. Its outer hole then sits 4.4 mm nearer to the nose than the shaft's middle.
- With the frame on: lay the hanger upside down on its flat plate and stand a set square beside the two tubes. The tube near the table should be 6 mm nearer to the nose than the other one. Each millimeter is 1.6 degrees.
- **The shaft's teeth are coarse.** The data sheet of the sister model X08 V6.0 lists 15 teeth, so a tooth is probably 24 degrees. A two-ended arm fits in steps of 12 degrees, because 15 is odd, and a cross in steps of 6. Try the arms in the bag, and enter what is left in the settings. If the servo does stop at 120 degrees, that much is lost at one end of the range.

**Lens fields used:** 72 x 44 degrees for the 24 mm main lens, 106 x 74 for the 13 mm ultra-wide. "In" means how far a part reaches into the picture from its edge.

| Cradle tilt, drone level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| level | clear | clear | clear | clear |
| 30 down | clear | leg tip 7.4 in | clear | clear |
| 60 down | clear | leg tip 14.2 in | clear | leg tip 1.2 in |
| 70 down | clear | leg tip 13.2 in | clear | leg tip 3.7 in |
| 90 down | clear | clear | clear | leg tip 4.8 in |
| 20 up | clear | clear | clear | propeller 5.3 in |
| 50 up | guard 7.3 in, propeller 0.9 in | guard 33.2 in, propeller 27.2 in | propeller 15.5 in | propeller 37 in |
| 55 up | guard 13.3 in, propeller 6.9 in | guard 37 in | propeller 19.8 in | propeller 37 in |

| Drone leans nose down, camera held level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| 0, 10 | clear | clear | clear | clear |
| 20 | clear | clear | clear | propeller 5.3 in |
| 30 | clear | guard 8.4 in, propeller 2.4 in | clear | propeller 16.9 in |
| 40 | clear | guard 20.7 in, propeller 14.6 in | propeller 5.5 in | propeller 28.7 in |
| 45 | guard 1.4 in | guard 26.9 in, propeller 20.8 in | propeller 10.7 in | propeller 34.0 in |
| 50 | guard 7.3 in, propeller 0.9 in | guard 33.2 in, propeller 27.2 in | propeller 15.5 in | propeller 37 in |
| **Picture is clean up to** | **43.5** (guard first, propeller at 49.5) | **22.5** (guard first, propeller at 28) | **35** (propeller) | **15** (propeller) |

### (d) Sensors, scanner and other positions (m)

Positions are the middle of each sensor's face. The number is the link board's port.

| Port | Direction (forward, right, down) | Clockwise from the nose | S position | S socket points | S half turn | S turn, clockwise looking out | L position | L socket points | L turn |
|---|---|---:|---|---|---:|---:|---|---|---:|
| 0 nose | 1, 0, 0 | 0 | 0.0771, 0, -0.0030 | up | - | 0 | 0.1371, 0, -0.0095 | up | 0 |
| 1 front right | 0.5, 0.866, 0 | 60 | 0.0812, 0.1048, -0.0160 | down and left | yes | **45** | 0.1175, 0.1260, 0.0225 | up | 0 |
| 2 rear right | -0.5, 0.866, 0 | 120 | -0.0844, 0.1030, -0.0160 | down and left | yes | **45** | -0.1175, 0.1260, 0.0225 | up | 0 |
| 3 tail | -1, 0, 0 | 180 | -0.1341, 0, -0.0328 | up | - | 0 | -0.1611, 0, -0.0388 | up | 0 |
| 4 rear left | -0.5, -0.866, 0 | 240 | -0.0812, -0.1048, -0.0160 | down and left | yes | **45** | -0.1175, -0.1260, 0.0225 | up | 0 |
| 5 front left | 0.5, -0.866, 0 | 300 | 0.0844, -0.1030, -0.0160 | down and left | yes | **45** | 0.1175, -0.1260, 0.0225 | up | 0 |
| 6 upward | 0, 0, -1 | - | -0.1288, -0.0204, -0.0656 | to the nose | - | - | -0.1559, -0.0214, -0.0866 | to the nose | - |

- **An option:** by their maker's data sheet, these seven sensors reach only 0.2 to 0.5 m in daylight and 0.8 to 2 m in the dark. So the scanner is the obstacle sensor, and they are a last-moment net.
- **Turned boards:** Dragon-S's four corner boards hang with the socket down (the half turn), because the guard's lip is right above them and a cable leaving upward would cross the propeller's inlet. Each is then turned by another 45 degrees, clockwise for somebody who looks out with it. Its square field stands on a corner, so neighbors overlap at the horizon. The gap that is left between two neighbors ends about 0.5 m from the sensors. "Left" in the table is also as seen looking out.
- **View on Dragon-S:** nothing reaches into any of the seven 60 x 60 degree fields, at any cradle tilt. The nearest part is the guard, 11 degrees outside the nose sensor's field and 14 degrees outside the corner sensors' fields. **On Dragon-L (earlier version):** the propeller tips are 1.1 degrees outside a 74 x 74 degree field at the four corner sensors.
- No sensor board looks down. The flow and range sensor does that.
- **Cables:** S needs 200 mm for ports 0 and 1, and 300 mm for the other five. L needs 200 mm for ports 0, 1 and 5, and 300 mm for the other four. The routes on S, from port 0 to port 6, are about 73, 191, 283, 234, 223, 229 and 195 mm long, with 25 mm of slack.
- **If you leave the seven sensors off Dragon-S:** the boards, their 14 small screws and the cables go, which saves 10.2 g. Their holders stay, because they are part of other prints: four in the guard and two in the sky mast. The nose frame (1.1 g) stays too, because the cradle's two front screws are as long as it needs. The pack's mark does not move.

| Other positions | S | L |
|---|---|---|
| Scanner, middle of its base | 0.0295, 0, -0.0614 | 0.0110, 0, -0.0834 |
| Axis its head turns about | 0.0295, 0.0039 | - |
| Scan plane, looking all round (27 mm above the base on S; L still shows the earlier 18 mm) | z -0.0884 | z about -0.101 |
| Scanner's cable side, and its zero direction | right; zero to the nose | nose |
| Highest other part, below the scan plane | z -0.0734: 15 mm clear, 11 mm below the window's lower edge | z -0.0945 |
| Cradle tilt axis | 0.0400, -, 0.0620 | 0.1000, -, 0.0625 |
| Main lens, cradle level | 0.0633, 0.0414, 0.0836 | 0.1233, 0.0414, 0.0841 |
| Ultra-wide lens, cradle level | 0.0633, 0.0510, 0.0670 | 0.1233, 0.0510, 0.0675 |
| Satellite receiver | -0.1170, -0.0020, -0.0660 | -0.1440, -0.0020, -0.0885 |
| Flow sensor, looking down | -0.1240, 0, 0.0030 | -0.0985, 0, 0.0195 |
| Stop-switch receiver (size rough) | 0.0115, 0.0144, -0.0025 | - |
| Its antenna, middle | 0, 0.0700, -0.0105, lying sideways | - |
| Flight controller | -0.0140, 0, -0.0055 | 0, 0, -0.0200 |
| Link board | 0.0295, 0, -0.0410, flat, parts up | 0.0495, 0, -0.0280, upright, parts to the tail |
| Link board's antenna edge | left | up |
| Link board's edge with ports 0 to 3 and the servo | nose | right |
| Link board's USB edge | right | down, over a window in the plate |

**The scanner is standard on both drones.** On Dragon-S it stands on a printed plate (`prints/scanner_plate.*`) on four M2 x 15 nylon posts. An M2 x 10 nylon screw from below, through the rail and the link board, holds each post. The scanner's own three holes take M2 x 8 screws with nuts: two of steel on the cable's side, and one of nylon near the link board's antenna. The three holes' spacing is printed in the scanner's data sheet, but their place in its outline is scaled from the drawing, good to about 0.3 mm. Check them on paper before you order the print.

- **The scanner's circle on Dragon-S is free all the way round,** at every cradle tilt and with both packs. No part of the drone reaches the beam. The highest one, the mast, ends 15 mm below it: 5.2 degrees under the beam, at 173 degrees clockwise from the nose and 164 mm away. The data sheet lets the beam lean by up to 2 degrees.
- **The link board's PAIR and RESET buttons stay free** beside the scanner. The end of a pen reaches them from above. No opening was needed.
- **The post beside the link board's scanner socket** has 0.4 mm of room when a flat side faces the socket, and less than 0.1 mm when a corner does.

**Dragon-S's flow sensor** sits under the foot of the tail, 121.5 mm above the plane of the feet. It sees straight down past the pack, with nothing within 23 degrees of straight down (22 degrees with the LiPo pack). Its middle lies 44 mm outside the rear propellers' circles.

**The stop switch's receiver** is an ordinary 2.4 GHz model-radio receiver: RadioMaster RP1 V2 on Dragon-S. No drawing of it was found, so its size is rough: 11 x 16 x 3 mm, with a crossbar antenna up to 60 mm long. On Dragon-S it is taped to the base plate, right of the flight controller, with a cable tie round the plate's edge. Its antenna lies sideways under a small bar on the guard's right side. The antenna's nearest carbon or metal is 22 mm away, the propellers' reach 12.6 mm, the link board's antenna 80 mm and the satellite receiver 124 mm.

| Receiver | Flight controller, UART6 pads | Wire |
|---|---|---|
| 5 V | 5 V | 28 AWG, 80 mm |
| GND | GND | 28 AWG, 80 mm |
| TX | RX6 | 28 AWG, 80 mm |
| RX | TX6 | 28 AWG, 80 mm |

### (e) Phone and cradle above the plane of the landing feet (mm)

| Cradle tilt | -90 | -75 | -60 | -45 | **-37** | -30 | -15 | 0 | 15 | 30 | 45 | 55 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dragon-S (15 asked) | 35.5 | 27.0 | 21.0 | 17.8 | **17.4** | 17.7 | 20.6 | 26.2 | 28.3 | 32.6 | 38.9 | 44.1 |
| Dragon-L (20 asked) | 41.0 | 32.6 | 26.6 | 23.5 | **23.1** | 23.4 | 26.3 | 31.7 | 34.1 | 38.4 | 44.7 | 49.9 |

The lowest part is always the cradle, at worst 37 degrees down. The main lens stays 39.2 mm (S) and 44.8 mm (L) up when the camera looks straight down. The rubber balls sag about 1 mm more under the phone. In a hard landing they give further, about 6 mm at 5 g by hand calculation. Dragon-S's battery tray ends 43.6 mm above the feet.

### (f) Areas for the drag estimate (m2)

Outlines of everything but the propellers, drone and phone level. The seven short-range sensors add 0.0002 at most:

| | Front | Side | Top |
|---|---:|---:|---:|
| S, standard, Li-ion pack | 0.0224 | 0.0207 | 0.0235 |
| S, standard, LiPo pack | 0.0224 | 0.0191 | 0.0239 |
| S, standard, Li-ion pack, without phone and tilting cradle | 0.0133 | 0.0190 | 0.0226 |
| L, whole drone with the scanner | 0.0252 | 0.0191 | 0.0272 |
| L, whole drone without the scanner | 0.0241 | 0.0169 | 0.0271 |
| L, without phone and tilting cradle | 0.0150 | 0.0180 | 0.0250 |
| Phone and tilting cradle alone | 0.0112 | 0.0019 | 0.0028 |

### (g) The phone in the propellers' streams

Seen from above, the phone and its cradle cover part of the two front propellers' circles. The air that hits them pushes the nose down and pushes the drone sideways. The rear circles stay free of the phone.

| Cradle tilt | S: part of each front circle covered | S: front thrust lost, by hand | L: covered | L: lost |
|---|---:|---:|---:|---:|
| level | 22 % | 9 to 16 % | 6 % | 2 to 3 % |
| 15 down or up | 35 % | 14 to 29 % | 9 % | 4 to 5 % |
| 30 down or up | 47 % | 12 to 40 % | 12 % | 3 to 7 % |
| 45 down | 59 % | 29 to 49 % | 15 % | 7 to 9 % |
| 60 down | 66 % | 49 to 67 % | 17 % | about 13 % |
| 70 down | 67 % | 59 to 78 % | 17 % | 15 to 16 % |
| 50 up | 62 % | 36 to 52 % | 15 % | 9 to 10 % |

- **How sure:** the covered parts are measured on the model. The lost thrust is a hand estimate from momentum theory for a hover in still air, good to about a third. Nothing here has been measured on a motor.
- **A second look:** in the 3D tool's own rough air model, Dragon-S takes off and hovers with the phone level. It holds a hover down to about 35 degrees of cradle tilt, leaning back by up to 16 degrees, and does not lift at 40. A drone that leans back needs still more cradle tilt for the same picture.
- **What it means:** Dragon-S may not be able to hover with the camera steeply down. Dragon-L is much less affected.
- **A cheap check before you order prints:** on the motor test rig, hold a 150 x 72 mm board under one propeller, its middle 85 to 100 mm below the blades. Its long middle line passes 14 mm beside the motor's axis, and one end reaches 21 mm past it. Turn it about that line: on edge, then 30, 45 and 70 degrees flatter. Compare the thrust with and without it.
- **Ways out, none of them drawn yet:** allow only the tilt that the bench check supports. Or move the cradle 40 mm back, between the front and rear circles, with the pack on top again: the phone would then cover 10 % of each front circle when level and 28 % at 45 degrees down, and the loss would drop to between a third and a half.

## 3. Checks done on the model

**No parts overlap:** checked with every part in place and through the whole tilt travel, on Dragon-S with both packs. The order of assembly was checked too: every part can go in at its step.

| Least distance | S | L |
|---|---|---|
| Propeller to its guard ring | 1.8 mm (the ring is meant to fit this closely) | open propellers |
| Propeller to the nearest other part | 5.0 mm, top rail (behind the ring's lip); next 8.0 mm, long screws | 9.3 mm, rear posts |
| Propeller circle to propeller circle | 18.8 mm | 36.7 mm |
| Propeller to phone and cradle, any tilt | 36 mm | 44 mm |
| Tilting cradle to the legs, any tilt | 13.4 mm | 20.8 mm |
| Tilting cradle to the rubber balls, and to the loose screws that are meant to catch the phone if a ball tears | 5.5 mm | 5.5 mm |
| Tilting cradle to its own upper plate | 14.8 mm | 14.8 mm |
| Tilting cradle to the rest of the airframe | 14.1 mm, Li-ion pack's grip pad, straight down (LiPo tray 17.4 mm) | 17.7 mm |
| Satellite receiver to the phone | 169 mm | 255 mm |
| Link board's antenna to the nearest metal, carbon or battery | 26 mm | 16 mm |
| Stop-switch antenna to the nearest metal, carbon or battery | 22 mm | - |
| Share of each rear propeller's circle under the pack, seen from below (motor left out) | Li-ion 0.3 %, with tray and straps 2.0 %; LiPo 3.0 %, with tray and straps 5.4 % | - |

**Strength, as estimates for one part at a time.** The factor is strength divided by stress.

| Check | Load | Factor (asked) | Bend (allowed) |
|---|---|---|---|
| S guard, knock on a ring | 60 N inward | 2.85 (1.5) | 0.86 mm (6) |
| S guard, hard landing on two legs at 5 g | 20.9 N up and 10.2 N aside on one leg | 2.05 (1.5) | 2.62 mm (6) |
| S battery tray, pack pushed aside at 5 g | 10.2 N (LiPo 10.1 N) | 5.54 (2), LiPo 5.53 | 1.54 mm (3), LiPo 1.20 mm |
| S battery tray, knock from below at its rear end | 20.9 N, 2.5 times the drone's weight | 2.32 (2), LiPo 2.89, rough estimates | 0.33 mm (3), LiPo 0.68 mm |
| S top rail, with the scanner, link board and mast, hard landing at 5 g | 4.2 N down and 2.1 N aside | 6.14 (2) | 0.49 mm (2) |
| L arm, landing on two legs at 5 g | 33.5 N up and 17 N aside | 3.11 (2) | 4.44 mm (6) |
| L arm, full thrust | 25 N | 4.50 (3) | 1.59 mm (4) |
| L foot, leg socket in that landing | 33.5 N up and 17 N aside | 4.81 (2) | 0.20 mm (1.5) |
| Cradle hanger at 5 g | 12.3 N down and 6.2 N aside | 4.54 (2) | 2.94 mm (3) |
| Cradle jaw, clamped | 20 N from the thumbscrew, 4.8 N from each ring, 5 N pull | 2.89 (2) | 1.37 mm (1.5) |
| Cradle frame, clamped | 20 N from the thumbscrew, 4.8 N from each ring, 5 N pull | 2.15 (2) | 1.15 mm (1.5) |

These checks leave out fatigue, cold, print direction, crashes and vibration. The guard should keep fingers out of the propellers from the side, but it is open above and below.

**What the newer parts are meant to do:**

- **Wider ends of the guard's nose spokes:** spread the load of a hard landing where the spokes meet the rings. That is where the earlier shape gave way first.
- **Battery tray:** carries the pack between the two rear propeller streams, keeps it from tipping, and takes the first knock if a leg gives way. It is checked for a knock of 2.5 times the drone's weight. A harder one can break it and reach the pack, so look the pack over after any hard landing.
- **Washers under the heads and nuts that press on printed nylon:** spread the load, so the clamp doesn't fade as the nylon creeps. A bare M3 head at 0.6 N m presses with about 59 MPa, and PA12 gives way near 48. With a 7 mm washer it is about 33 MPa, and 22 MPa at 0.4 N m, the torque to use. On Dragon-S, the motor screws bear on carbon.
- **Two silicone rings on the cradle:** a second hold for the phone. They are meant to keep it clamped if the thumbscrew works loose. Together they pull about 10 N on a 150 mm phone and about 6 N on a 146.6 mm one (iPhone 15 Pro), by hand calculation.
- **Ties for the battery wires:** keep both wires and the balance plug out of the propellers' reach.

## 4. Parts to have made

Prices are **my own rough estimates, not quotes**. The low end is an overseas hobby service, the high end a one-off from a US shop. The one real price I found is $53.42 for a single 85 x 83 x 1 mm carbon part at SendCutSend. Upload the files for real quotes.

### Dragon-S, about $155 to $560

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Base plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 26.1 | $30 to $100 | `plates_dxf/base_plate.dxf` |
| Guard frame | PA12 | MJF or SLS | 1 | 81.4 | $39 to $139 | `prints/guard.stl`, `.step` |
| Battery tray | PA12 | MJF or SLS | 1 | 14.6 | $9 to $33 | `prints/battery_tray_liion.*` or `battery_tray_lipo.*`, for your pack |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 12.7 | $8 to $30 | `prints/hanger.stl`, `.step` |
| Top rail | PA12 | MJF or SLS | 1 | 11.3 | $8 to $28 | `prints/rail.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 10.2 | $7 to $26 | `prints/cradle_frame.stl`, `.step` |
| Sky mast | PA12 | MJF or SLS | 1 | 6.4 | $5 to $20 | `prints/sky_mast.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 6.1 | $5 to $20 | `prints/cradle_jaw.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Scanner plate | PA12 | MJF or SLS | 1 | 3.1 | $4 to $15 | `prints/scanner_plate.stl`, `.step` |
| Nose pod | PA12 | MJF or SLS | 1 | 1.1 | $3 to $12 | `prints/nose_pod.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.8 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Tray nut holder | PA12 | MJF or SLS | 1 | 0.4 | $3 to $11 | `prints/tray_nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 0.7 | $3 to $11 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $12 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.8 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Carbon tube (5 mm outside, 3 mm inside, 132 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 2.6 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm | cut with scissors | 1 | 0.6 | $2 | |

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

The cradle ($40 to $150) is in both sums, but you need only one. **Both drones with one cradle: about $310 to $1,165.** The sums leave out shipping and the carbon tubes. The high end would take most of the whole budget for both drones, so get quotes for one combined order.

- **Plates:** outlines are at finished size, all on one layer (`CUT`), with no engraving. The cutter allows for its own tool. Ask for 0/90 weave with the fibers along the long side, and for sealed or sanded edges.
- **PA12 prints:** MJF or SLS, standard finish, black or dyed. No supports and no special direction. The 1.4 and 1.7 mm holes are pilots for M1.6 and M2 screws, which cut their own thread. The hanger and the sky mast each have one tiny spot that is only about 0.5 mm thick, so a service may flag them.
- **Soft prints:** TPU of about 90A.

## 5. Screws and standoffs to buy

Counts are exact and include one cradle in each column. Buy about 20 % spare.

| Fastener | Dragon-S | Dragon-L |
|---|---:|---:|
| M1.6 x 4 socket-head screw, 3 mm head, for the short-range sensors only | 14 | 14 |
| M2 hex nut | 6 | - |
| M2 nylon hex nut | 1 | 4 |
| M2 x 10 nylon pan-head screw | 4 | - |
| M2 x 12 button-head screw, class 10.9 | 4 | - |
| M2 x 15 mm nylon standoff, 4 mm hexagon, female threads at both ends | 4 | - |
| M2 x 6 button-head screw, class 10.9 | 2 | 2 |
| M2 x 6 nylon pan-head screw | 4 | - |
| M2 x 8 button-head screw, class 10.9 | 36 | 2 |
| M2 x 8 nylon pan-head screw | 1 | 4 |
| M3 clearance spacer, aluminum, 5 x 7 mm | - | 3 |
| M3 flat washer, 7 mm outside, 0.5 mm thick, steel | 5 | - |
| M3 hex nut | 1 | 5 |
| M3 nylon hex nut | 2 | 2 |
| M3 nylon-insert locknut | 11 | 12 |
| M3 x 10 button-head screw, class 10.9 | 6 | 6 |
| M3 x 12 button-head screw, class 10.9 | 2 | 18 |
| M3 x 16 button-head screw, class 10.9 | - | 7 |
| M3 x 25 nylon button-head screw with one nylon nut and a 9 mm washer | 2 | 2 |
| M3 x 30 thumbscrew with a 10 mm knurled plastic head | 1 | 1 |
| M3 x 35 aluminum standoff, female threads, 5 mm round | - | 11 |
| M3 x 35 button-head screw, class 10.9 | - | 4 |
| M3 x 40 button-head screw, class 10.9 | 2 | - |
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
| Battery strap (Hook-and-loop battery strap, 12 mm wide, 250 mm long, rubber-lined) | 2 | 1.7 |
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

Also needed: sensor cables as in 2(d) if you fit the short-range sensors, slow epoxy, flexible glue, medium threadlocker, foam tape, silicone wire (16 AWG for S's battery lead, 12 AWG for L's, 28 AWG for the stop switch's receiver), solder, cable ties 2 mm wide, a balance charger, a battery bag that is meant to resist fire, and a current limiter for the first power-up. The second packs are a 4S 1800 mAh LiPo (S, 205 g) and a 6S 2200 mAh LiPo (L, 349 g).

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
12. Stick the two nut holders on the base plate
13. Set the guard on the base plate
14. Screw in the four motors
15. Screw down the four leg blocks
16. Glue in the legs
17. Solder the wires to the flight controller
18. Slide the flight controller into place
19. Tape in the stop switch's receiver
20. Screw the battery tray under the plate
21. Fit the nose frame
22. Screw on the four corner sensors (option)
23. Build the mast on the top rail
24. Mount the link board on the rail
25. Put the scanner on its plate
26. Bolt the rail onto the guard
27. Connect the sensors
28. Hang the cradle under the nose
29. Test it with the propellers off
30. Screw on the propellers
31. Put the phone in
32. Strap on the battery
33. Check the balance
34. Check these before you fly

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

1. The battery's plug, then the phone: take off the two rings and open the thumbscrew.
2. The servo's plug on Dragon-S's link board, and the tie that holds its cable.
3. The two front M3 x 12 screws, from above. They also hold the nose sensor's frame, so tape that frame to the plate.
4. The two rear M3 x 10 screws, from below, with a 100 mm long 2 mm hex key through the small holes in the cradle's lower plate. They stay in the cradle. Their nuts stay on the drone, in the nut bar.
5. Lower the cradle until its two loose safety screws are out of the plate.

It goes onto Dragon-L in the reverse order. Dragon-L needs its own nose sensor's frame, nut bar with two locknuts, and two M3 x 12 screws, which are in its lists. Enter the same servo correction in Dragon-L's settings, and repeat the bench test with the propellers off. Dragon-S does not balance without the cradle and the phone, so it cannot fly meanwhile.

### Checks before flying

- **Before each flight:** the battery wires and the balance plug lie under their tie, both straps are tight with their loose ends tucked in, both silicone rings are on, the scanner's window is clean, and the stop switch answers.
- **Before the first flight of each day:** try every motor screw with the key, and every propeller screw (S) or propeller nut (L). None of them may turn.
- **Now and then:** the cradle's four M3 screws and the mast's two press on printed nylon without washers. They sit in locknuts, so tighten them only until they are snug, about 0.3 N m.

## 8. Where the design misses what was asked

| Asked | Got | Why |
|---|---|---|
| S take-off mass 742 g, L 1,350 g | 841 g and 1,369 g | See 2(a) |
| Cradle 26 to 30 g | 50.1 g | The hanger has to stay stiff behind the balls, and the phone is held at both ends and by two rings |
| S guard with plate 95 g | 107.5 g | The guard also holds the legs, four sensor seats and the receiver's antenna |
| Height about 150 mm | S 221 mm, L 225 mm (249 with the scanner) | The legs must keep the phone off the ground at every tilt, and the scanner stands on top |
| S footprint 216 x 216 mm | 221 x 244 mm | The corner boards stand on a corner, and the tail mast keeps the satellite receiver away from the phone |
| S LiPo pack over no more than 5 % of a rear propeller's circle | 3.0 %, 5.4 % with its tray | The pack is 30 mm wide, and the gap between the streams 19 mm |
| L up-travel close to 60 degrees | 55 | The servo's strap meets the upper cradle tube at 58 |
| 145 degrees of travel | 120 used | The servo's limit, see 2(c) |
| Camera 70 degrees down in flight | S: possibly not flyable | The phone then covers two thirds of each front propeller's circle, see 2(g) |

## 9. Check before you order

- **Scanner:** the place of its three screw holes is scaled from the maker's drawing. Check it on paper against the real part before you order `scanner_plate` (S).
- **Servo:** the screw lugs' position is an assumption. Measure yours.
- **Phone corners:** a 14 mm corner radius is assumed, and the jaws hold only there. Print the outline at full size and lay your phone on it.
- **Rubber balls:** 0.55 N/mm each is assumed. That gives a bounce of about 12 Hz with the hanger's own bend. Stiffer balls raise it.
- **L bottom plate:** 2.5 mm carbon is less common than 2 or 3 mm. A 3 mm plate has not been checked in the model.
- **S pack and the propellers:** the share of the circles that the pack and its tray cover is listed in section 3. The lost thrust is not modelled.
- **Stop-switch receivers:** their sizes and antenna lengths are rough. Measure them before you order the guard (S), which holds the antenna.
- **Pack sizes:** the trays fit packs of just the listed width, with 0.8 mm of room on each side. Measure your pack before you order the tray.
- **Not reachable from this session:** `www.waveshare.com`, `www.kst-servo-shop.de`, `kstservos.com`, `sendcutsend.com` and `all3dp.com`. They would have to be allowed in the session's network settings to check the points above and the prices.

## 10. Sources

- Servo: [KST X08H Plus data sheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X08H_Plus_V6.0_Technical_Specifcation_2c0e6b3f-2790-48ed-af3e-f073ece7d97a.pdf?v=1739340129), [Hyperflight](https://www.hyperflight.co.uk/products.asp?code=KST-X08H-PLUS&name=kst-x08h-plus-servo-5-3kg-cm-0-09s-9-0g-8mm), [Rotorama](https://www.rotorama.com/product/kst-x08h-plus-9-5g-0-09s-5-3kg)
- Servo's sister model with 15 teeth: [KST X08 V6.0 data sheet](https://cdn.shopify.com/s/files/1/0759/8009/files/X08_V6.0.pdf)
- Stop-switch receiver: [RadioMaster RP1 V2 at GetFPV](https://www.getfpv.com/radios/radio-accessories/radiomaster-rp1-v2-expresslrs-2-4ghz-nano-receiver-w-65mm-ufl-t-antenna.html)
- Phone sizes: [Apple](https://support.apple.com/en-us/121031)
- Scanner: [RobotShop](https://robotshop.com/products/ldrobot-dtof-lidar-stl-27l), [manual](https://cdn.robotshop.com/media/L/Ldr/RB-Ldr-10/pdf/ldrobot-dtof-lidar-stl-27l-manual.pdf), [data sheet](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf)
- 300 mm sensor cable: [Adafruit 5384](https://www.adafruit.com/products/5384), [Pololu 5521](https://www.pololu.com/product/5521)
- Carbon price example and stocked thicknesses, seen only as a search summary: [SendCutSend](https://sendcutsend.com/materials/carbon-fiber/)
