# Dragon airframes: CAD, parts and numbers

Two camera drones that carry an iPhone Pro in a tilting cradle: **Dragon-S** (small, guarded propellers) and **Dragon-L** (7-inch propellers, for wind). Nothing here has been built or flown. Every number comes from the CAD model, and every strength result is an estimate. Someone qualified should check these files before you order parts or fly.

**State:** the rows, files and pictures of both drones are up to date with the changes that came out of the safety review. Build Dragon-S first. It flies on one kind of battery only, a 4S LiPo pack. Both drones have the scanner on top as standard, and the seven short-range sensors are an option.

- **Dragon-S:** the phone hangs under the middle, in the gap between the front and the rear propellers. The battery lies above the plate. A ring goes round each propeller, and a guard covers it from above. From below, the propellers are open.
- **Dragon-L:** the phone hangs under the nose, and the battery sits in a tray under the rear. Its propellers are open on all sides.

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

**Frame.** Dragon-S: one 2 mm carbon plate under a printed guard of four rings. A printed top guard closes each ring from above, on three pegs and two screws, and a strip of soft foam runs round the outside of the rings. The phone's cradle hangs under the plate's middle, in the gap between the front and the rear propellers. A printed rail stands on the plate. The battery slides into it right above the phone, and a printed cap closes the trough for its lead. The rail's deck carries the scanner, the link board toward the nose, and the satellite receiver at the tail. Dragon-L: four 5 mm carbon arms clamped between a 2.5 mm bottom plate and a 2 mm clamp plate, with a 2 mm top plate on aluminum standoffs. The phone's cradle hangs under its nose. The battery sits in a printed tray under its rear, behind the phone. The legs are carbon tubes on both. Dragon-S has none at the front right, where the ultra-wide camera would see it. Its right leg stands beside the phone instead. The cradle is the same unit on both. It is built once, with Dragon-S, and moves over with four screws (see section 7).

| | Dragon-S | Dragon-L |
|---|---|---|
| Overall size, width x length x height | 255 x 274 x 233 mm, with the foam strip | 330 x 351 x 229 mm |
| Circles the propellers sweep | inside the guard | 390 x 390 mm |
| Motors, from the center | **72 mm ahead/behind and 54 mm aside** | 106 mm and 106 mm |
| Mass of the model, LiPo pack (the wires that are not drawn add about 17 g: 912 g and 1,322 g at take-off) | 895 g, 905 g with the short-range sensors | 1,304 g, 1,315 g with the short-range sensors |
| Mass of the model, Li-ion pack (1,400 g at take-off) | not used | 1,382 g, 1,392 g with the short-range sensors |

## 2. Numbers for the simulator, the firmware and the app

Body axes: x forward, y right, z down. The origin is the center of the four motors at the height of the main plate's top face. The propeller discs are at z = -0.0226 m (S) and -0.0313 m (L).

### (a) Mass, line by line (g)

| Item | S planned | S in CAD | L planned | L in CAD |
|---|---:|---:|---:|---:|
| Frame: plates, guard or feet, battery tray, rail, mast, brackets, standoffs | 110 | **156.5** | 215 | 213.1 |
| Four top guards with their screws | - | **36.8** | - | - |
| Foam strip round the rings | - | 3.3 | - | - |
| Legs with tips | 12 | 13.2 | 25 | 21.0 |
| Flight and speed controller | 10 | 10.0 | 24 | 24.0 |
| Satellite receiver | 7.7 | 7.7 | 10.5 | 7.5 |
| Flow and range sensor | 1.5 | 1.5 | 8 | 8.0 |
| Link board | 10 | 10.0 | 10 | 10.0 |
| Seven short-range sensors with screws and part of each cable: an option, not in the totals in CAD | 18 | (10.2) | 18 | (10.2) |
| Tilt servo with its arm | 9.5 | 9.9 | 9.5 | 9.9 |
| Cradle without servo and phone (L: with its plate or boom) | 26 | **56.0** | 45 | 56.0 |
| Scanner and its stand | - | **46.5** | 57 | 48.7 |
| Remote ID module | 5 | 5.0 | 5 | 5.0 |
| Stop-switch receiver with antenna | - | 2.7 | - | 5.1 |
| Wiring (CAD: the capacitor only) | 10 | 3.0 | 15 | 5.0 |
| Battery lead with its cap, straps, liners, screws and nuts | 17 | 32.1 | 20 | **79.2** |
| Small parts (CAD: the grip pad only) | 5 | 0.8 | 5 | 1.0 |
| Motors | 72 | 72.0 | 216 | 216.0 |
| Propellers with their screws or nuts | 9.2 | 11.3 | 22 | 27.6 |
| Phone | 211 | 211.0 | 211 | 211.0 |
| LiPo pack | 205 | 205.0 | 349 | 349.0 |
| **Total with the LiPo pack** | **739** | **895** | **1,265** | **1,304** |
| Li-ion pack instead | - | - | 434 | 434.0 |
| **Total with the Li-ion pack** | - | - | **1,350** | **1,382** |

Dragon-L's LiPo tray is 5.4 g heavier than the Li-ion one, because its floor is closed. Its pad weighs 4.0 g and its straps 1.1 g less.

Wires, the rest of the sensor cables, glue and tape are not drawn. Expect about 15 to 20 g more on the scale, on either drone.

**Dragon-S's model is 156 g over the plan, and the drone with its wires about 170 g.** The scanner, which the plan left out, adds 46.5 g, the frame 46.5 g, the top guards 36.8 g, the cradle 30.0 g, the lead, screws and small parts 15.1 g, the foam strip 3.3 g, the stop switch's receiver 2.7 g, and smaller lines 3.7 g. The short-range sensors that stay off, and lines that are not fully drawn, take 29 g off again.

**The changes after the safety review added 72 g to Dragon-S; the aim was 40 g or less.** The top guards with their screws take 36.8 g of that, the stiffer rings 14.0 g, the stronger phone clamp 5.3 g, the foam strip 3.3 g, the heavier plug and lead 3.0 g, the rail 2.9 g, the lead's cap 2.6 g and the plate 2.1 g. Liners, strap loops and small screws are the rest.

**Dragon-L is 32 g over the plan.** Its screws, nuts, straps and battery lead weigh 59 g more than planned, and its cradle 11 g more. The short-range sensors that stay off, and lines that are not fully drawn, take much of that off again.

| Heaviest structural item on Dragon-S | Mass | Lighter version | Would it still pass? |
|---|---:|---|---|
| 1. Guard frame | 103.9 g | ring walls thinner than the present 1.5 mm | **No.** The hard landings pass at 1.56 and 1.58 against 1.5, and the knock on the rear right ring at 3.09 against 3. |
| 2. Base plate | 29.6 g | 1.5 mm instead of 2: 7.4 g less | **Not known.** No stress check covers this plate. It would keep about 42 % of its stiffness in bending, and the guard leans on it: see section 3. |
| 3. Four top guards | 34.7 g | shallower, thinner or fewer members | **No.** A push of 20 N passes at 1.74 against 1.5. The members are as thin as a print house allows, and wider gaps would let a finger further in. |
| 4. Top rail | 22.4 g | shallower deck beams | **No.** A push of 40 N on the scanner passes at 2.04 against 2, and bends the deck by 2.6 mm of the 2.8 allowed. |
| 5. Legs with tips | 13.2 g | 10 mm shorter: 0.8 g less | **Strong enough, but too short.** The phone's ground clearance would drop from 20.5 to 10.5 mm, below the 20 mm asked for. |

The cradle's hanger (13.0 g) already bends 2.85 mm of the 3 mm allowed, so it cannot get lighter.

### (b) Center of gravity and inertia, phone level

| Case | Mass (kg) | CG forward (mm) | right | down | Ixx roll (kg m2) | Iyy pitch | Izz yaw | Ixz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| S: standard | 0.8945 | -0.4 | 1.4 | -2.0 | 0.00430 | 0.00417 | 0.00383 | -0.00006 |
| S, with the short-range sensors | 0.9047 | -0.5 | 1.4 | -2.3 | 0.00437 | 0.00428 | 0.00399 | -0.00007 |
| L, Li-ion: standard | 1.3821 | 0.6 | 0.8 | 17.7 | 0.00694 | 0.01240 | 0.01469 | -0.00103 |
| L, LiPo: standard | 1.3044 | 0.4 | 0.8 | 19.2 | 0.00698 | 0.01297 | 0.01516 | -0.00076 |
| L, Li-ion, with the short-range sensors | 1.3924 | 0.4 | 0.8 | 17.5 | 0.00705 | 0.01260 | 0.01496 | -0.00105 |
| L, LiPo, with the short-range sensors | 1.3146 | 0.2 | 0.8 | 19.0 | 0.00709 | 0.01317 | 0.01543 | -0.00079 |

Moments are about the center of gravity. Ixz is the tensor element (minus the sum of m x z). Ixy and Iyz are below 0.00013.

Dragon-S's center of gravity lies 20 to 21 mm below its propeller discs. It moves only a little when the camera tilts:

| S, standard, 211 g phone | 20 up | level | 30 down | 45 down | 70 down |
|---|---:|---:|---:|---:|---:|
| CG forward (mm) | -0.6 | -0.4 | -0.9 | -1.5 | -2.9 |
| CG down (mm) | -3.3 | -2.0 | -0.1 | 0.7 | 1.5 |
| Ixz (kg m2) | -0.00007 | -0.00006 | 0.00000 | 0.00005 | 0.00013 |

With or without the short-range sensors, and with a phone of 187 to 230 g, it stays within 1.6 mm of the middle between the motors when level, and within 3.4 mm from 70 degrees down to 20 up.

Dragon-L's center of gravity lies 49 to 51 mm below its propeller discs:

| L, Li-ion, standard, 211 g phone | 20 up | level | 30 down | 45 down | 70 down |
|---|---:|---:|---:|---:|---:|
| CG forward (mm) | 0.5 | 0.6 | 0.3 | -0.1 | -1.0 |
| CG down (mm) | 16.9 | 17.7 | 18.9 | 19.4 | 20.0 |
| Ixz (kg m2) | -0.00092 | -0.00103 | -0.00116 | -0.00120 | -0.00123 |

With either pack and a phone of 187 to 230 g, it stays within 2.4 mm of the middle when level, and within 3.6 mm over the same tilts. Ixz stays between -0.0005 and -0.0014.

| Where the pack sits | Its center behind the motors' center | Its front end | Mark on the drone | 1 mm of pack moves the CG by |
|---|---:|---:|---|---:|
| S, LiPo (107 x 36 x 29 mm, flat, the 107 mm across) | 1.4 mm ahead of it | 19 mm ahead | the grip pad, which is as deep as the pack; the line you draw over the pack's middle lies under the thin bar in the deck's window, 2 mm right of the drone's middle | 0.23 mm |
| L, Li-ion (75 x 65 x 43 mm, on its long side, 65 mm high) | 55 mm | 17.5 mm behind | the line beside "PACK END" on its tray, 92.5 mm behind | 0.32 mm |
| L, LiPo (110 x 36 x 46 mm, 46 mm high) | 67.5 mm | 12.5 mm behind | the same line on its own tray, 122.5 mm behind | 0.27 mm |

On Dragon-S, both heavy parts, pack and phone, sit on the line through the center of gravity. So a lighter phone shifts it by less than a quarter of a millimeter with the camera level, and the pack's place holds with and without the short-range sensors. Every kind of pack is a little different, so check the balance as the `Build it` tab shows.

On Dragon-L, the phone and the pack balance each other. Each tray has its own line, which holds with and without the short-range sensors. A 187 g phone (15 Pro) shifts the CG about 2 mm aft there, and a 230 g one about 1.6 mm forward, so the packs can stay at their lines.

### (c) Cradle travel, its drive, and what the lenses see

**What the parts allow: 90 degrees down to 55 degrees up on both drones.** They stay clear up to 57 degrees. At 58 the servo's strap touches the upper cradle tube.

**Drive: direct, 1:1.** The servo sits on the tilt axis and its arm screws straight onto the cradle's hub plate. There is no link and no gear.

**What to use on both drones: 70 degrees down to 50 degrees up, with the cradle 10 degrees down at 1500 us.** So one cradle serves both. KST lists 120 degrees of travel, which can be read as 1000 to 2000 us or as 900 to 2100 us, and I could not find out which. This range is 120 degrees wide, so the servo should reach it either way. The full 90 down stays possible after a bench test. The up limit never goes past 55.

| End of the range | Dragon-S | Dragon-L |
|---|---|---|
| 50 up | It leans 35 degrees at most, so the picture stays level. But beyond a lean of 16 degrees the foam strip, and then the guard, enter the main picture. | It leans 20 to 30 degrees in the winds it is rated for, so the picture stays level. In rough air it peaks near its limit of 55 degrees; above 50 the picture tilts by the rest for a moment. |
| 70 down | The main lens sees straight below, 2 degrees inside the lower edge of its picture. | The same. |

**How to see the 10 degrees:**

- Before the frame goes on: at 1500 us, the arm points up and 23 degrees toward the nose. Its outer hole then sits 4.4 mm nearer to the nose than the shaft's middle.
- With the frame on: lay the hanger upside down on its flat plate and stand a set square beside the two tubes. The tube near the table should be 6 mm nearer to the nose than the other one. Each millimeter is 1.6 degrees.
- **The shaft's teeth are coarse.** The data sheet of the sister model X08 V6.0 lists 15 teeth, so a tooth is probably 24 degrees. A two-ended arm fits in steps of 12 degrees, because 15 is odd, and a cross in steps of 6. Try the arms in the bag, and enter what is left in the settings. If the servo does stop at 120 degrees, that much is lost at one end of the range.

**Lens fields used:** 72 x 44 degrees for the 24 mm main lens, 106 x 74 for the 13 mm ultra-wide. "In" means how far a part reaches into the picture from its edge.

| Cradle tilt, drone level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| level | clear | foam strip 2.1 in, plate 0.8 in | clear | clear |
| 2 to 30 down | clear | clear | clear | clear |
| 60 down | clear | clear | clear | leg tip 1.0 in |
| 70 down | clear | clear | clear | leg tip 3.5 in |
| 90 down | clear | clear | clear | leg tip 4.6 in |
| 20 up | foam strip 3.5 in, plate 1.2 in | foam strip 24.7 in, propeller 17.7 in | clear | propeller 5.1 in |
| 50 up | guard, plate and propeller fill the lower half | the same | propeller 15.3 in | propeller 37 in |
| 55 up | guard, plate and propeller fill the lower half | the same | propeller 19.6 in | propeller 37 in |

| Drone leans nose down, camera held level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| 0 | clear | foam strip 2.1 in, plate 0.8 in | clear | clear |
| 10 | clear | foam strip 13.3 in, propeller 6.3 in | clear | clear |
| 15 | clear, by 1.6 | foam strip 19.0 in, propeller 12.0 in | clear | clear |
| 20 | foam strip 3.5 in, plate 1.2 in | foam strip 24.7 in, propeller 17.7 in | clear | propeller 5.1 in |
| 30 | foam strip 14.7 in, propeller 7.3 in | foam strip 36.3 in, propeller 29.4 in | clear | propeller 16.8 in |
| 40 | guard 22.0 in, propeller 18.8 in | guard and propeller 37 in | propeller 5.3 in | propeller 28.6 in |
| 45 | guard and propeller 22 in | guard and propeller 37 in | propeller 10.6 in | propeller 34.0 in |
| 50 | the same | the same | propeller 15.3 in | propeller 37 in |
| **Picture is clean up to** | **16.5** (foam strip first, propeller at 23.5) | **not quite level: from 2 degrees down** (foam strip first, propeller at 4.5) | **35** (propeller) | **15.5** (propeller) |

The plate's arm to the front right corner, its screws and the foam strip are what the lenses see first on Dragon-S. Before they came, the main picture was clean up to a lean of 20 degrees and the ultra-wide one up to 1. With the drone level, the main picture is clear from level to 90 degrees down, and the ultra-wide one from 2 to 90 degrees down. No leg is in either picture.

### (d) Sensors, scanner and other positions (m)

Positions are the middle of each sensor's face. The number is the link board's port.

| Port | Direction (forward, right, down) | Clockwise from the nose | S position | S socket points | S half turn | S turn, clockwise looking out | L position | L socket points | L turn |
|---|---|---:|---|---|---:|---:|---|---|---:|
| 0 nose | 1, 0, 0 | 0 | 0.1021, 0, -0.0140 | up | - | 0 | 0.1371, 0, -0.0095 | up | 0 |
| 1 front right | 0.5, 0.866, 0 | 60 | 0.0992, 0.1048, -0.0160 | down and left | yes | **45** | 0.1191, 0.1251, 0.0225 | up and right | **45** |
| 2 rear right | -0.5, 0.866, 0 | 120 | -0.1024, 0.1030, -0.0160 | down and left | yes | **45** | -0.1160, 0.1269, 0.0225 | up and right | **45** |
| 3 tail | -1, 0, 0 | 180 | -0.1021, 0, -0.0140 | up | - | 0 | -0.1611, 0, -0.0388 | up | 0 |
| 4 rear left | -0.5, -0.866, 0 | 240 | -0.0992, -0.1048, -0.0160 | down and left | yes | **45** | -0.1191, -0.1251, 0.0225 | up and right | **45** |
| 5 front left | 0.5, -0.866, 0 | 300 | 0.1024, -0.1030, -0.0160 | down and left | yes | **45** | 0.1160, -0.1269, 0.0225 | up and right | **45** |
| 6 upward | 0, 0, -1 | - | -0.0976, 0, -0.0696 | to the nose | - | - | -0.1559, -0.0214, -0.0716 | to the nose | - |

- **An option:** by their maker's data sheet, these seven sensors reach only 0.2 to 0.5 m in daylight and 0.8 to 2 m in the dark. So the scanner is the obstacle sensor, and they are a last-moment net.
- **Turned boards:** Dragon-S's four corner boards hang with the socket down (the half turn), because the guard's lip is right above them and a cable leaving upward would cross the propeller's inlet. Dragon-L's hang below the arms with the socket up. On both drones, each is then turned by another 45 degrees, clockwise for somebody who looks out with it. Its square field stands on a corner, so neighbors overlap at the horizon. The gap that is left between two neighbors ends about 0.6 m from the sensors on Dragon-S and 0.75 m on Dragon-L. "Left" and "right" in the table are also as seen looking out.
- **View on Dragon-S:** nothing reaches into any of the seven 60 x 60 degree fields, at any cradle tilt, so the firmware needs no masks. The nearest part is the foam strip, 6 degrees outside the fields of the nose and the tail sensors. The guard is 14 degrees outside those of the corner sensors, and the satellite receiver 25 degrees outside the upward one's. On Dragon-L, the propellers reach into the four corner sensors' fields, and nothing else does.
- **The mask for Dragon-L's corner sensors:** the propeller's tips pass 39 degrees above the horizon and 83 mm away, in the field's top corner. That is 0.2 degrees inside the field as seen from the sensor's middle, and 1.8 from the edge of its body. So only the top corner zone sees them: `{0x01}` in the firmware's layout. The careful choice also masks its two neighbors: `{0x03, 0x01}`.
- No sensor board looks down. The flow and range sensor does that.
- **Cables:** S needs 200 mm for port 0, 300 mm for ports 3, 5 and 6, and 400 mm for ports 1, 2 and 4. L needs 200 mm for ports 0, 1 and 5, and 300 mm for the other four. The routes on S, from port 0 to port 6, are about 169, 299, 373, 260, 355, 276 and 260 mm long, with 25 mm of slack, and on L 141, 190, 278, 263, 261, 196 and 280. On S they all start at the deck's nose and go down the front pillar, so that no cable hangs over a ring. A 400 mm cable is long for this kind of bus. If a sensor drops out, lower the bus speed in the link board's firmware first.
- **If you leave the seven sensors off:** the boards, their 14 small screws and the cables go, which saves 10.2 g on either drone. The holders stay. On S they are part of the guard and the rail, on L of the motor feet and the mast, and the cradle's front screws hold L's nose frame. The pack's place does not change.

| Other positions | S | L |
|---|---|---|
| Scanner, middle of its base | 0, 0, -0.0670 | 0, 0, -0.0640 |
| Axis its head turns about | 0, 0 | 0, 0 |
| Scan plane, looking all round, 27 mm above the base | z -0.0940 | z -0.0910 |
| Scanner's cable side, and its zero direction | nose; zero to the left | the same |
| Highest other part, below the scan plane | link board, z -0.0766: 17 mm clear, 13 mm below the window's lower edge | mast, z -0.0794: 12 mm clear, 8 mm below the window's lower edge |
| Cradle tilt axis | -0.0095, -, 0.0660 | 0.1000, -, 0.0625 |
| Main lens, cradle level | 0.0138, 0.0414, 0.0876 | 0.1233, 0.0414, 0.0841 |
| Ultra-wide lens, cradle level | 0.0138, 0.0510, 0.0710 | 0.1233, 0.0510, 0.0675 |
| Satellite receiver | -0.1120, 0, -0.0700 | -0.1440, -0.0020, -0.0735 |
| Flow sensor, looking down | -0.0840, 0, 0.0085 | 0.0250, 0, 0.0195 |
| Stop-switch receiver (size rough) | 0, -0.0802, -0.0170 | -0.0042, 0.0300, 0.0157 |
| Its antenna, middle | 0, -0.0935, -0.0155, lying fore and aft | two, crossing at 0, 0.0600, 0.0265, one sideways and one upright |
| Flight controller | -0.0086, 0, -0.0055 | 0, 0, -0.0200 |
| Link board | 0.0580, 0, -0.0700, flat, parts up | 0.0495, 0, -0.0280, upright, parts to the tail |
| Link board's antenna edge | left | up |
| Link board's edge with ports 0 to 3 and the servo | nose | right |
| Link board's USB edge | right | down, over a window in the plate |

**The scanner is standard on both drones.** On Dragon-S it stands on the rail's deck, and its head turns right above the drone's middle. Three M2 x 4 screws hold it; they cut their thread in closed posts. Use no longer ones: the battery lies below. On Dragon-L it stands on three posts on the top plate, above the middle too. The three holes' spacing is printed in the scanner's data sheet, but their place in its outline is scaled from the drawing, good to about 0.3 mm. Measure yours before you order the rail or the top plate.

- **The scanner's circle on Dragon-S is free all the way round,** at every cradle tilt. No part of the drone reaches the beam. The link board comes nearest: it ends 17 mm below the beam, 13 degrees under it, at 14 degrees clockwise from the nose and 90 mm away. The satellite receiver ends 21 mm below, 10 degrees under the beam, straight behind and 120 mm away.
- **On Dragon-L it is free all the way round as well,** at every tilt and with both packs. The mast ends 12 mm below the beam, 4 degrees under it, at 171 degrees clockwise from the nose and 163 mm away. The satellite receiver ends 13 mm below, 5 degrees under the beam, at 184 degrees and 153 mm. The data sheet lets the beam lean by up to 2 degrees.
- **For the flight controller's settings:** the scanner's place is x 0, y 0, z -94 mm on Dragon-S and z -91 mm on Dragon-L. Its turn is -90 degrees on both.
- **Dragon-S's link board:** its PAIR and RESET buttons stay free, and so does its USB socket. The end of a pen reaches the buttons from above. The plug of the scanner's cable passes a nylon screw's head by 0.3 mm.

**Dragon-S's flow sensor** sits under the plate's tail, 123 mm above the plane of the feet. It sees straight down behind the phone, with nothing within 27 degrees of straight down at any cradle tilt. Its middle lies 11 mm outside the rear propellers' circles. **Dragon-L's** sits under the bottom plate, just ahead of the middle and 111 mm above the plane of the feet. It has nothing within 32 degrees of straight down, and it lies 46 mm outside the front propellers' circles.

**The stop switch's receiver** is an ordinary 2.4 GHz model-radio receiver: RadioMaster RP1 V2 on Dragon-S and RP3 V2, with two antennas, on Dragon-L. No drawings of them were found, so their sizes are rough: 11 x 16 x 3 mm and 15 x 22 x 4 mm, with crossbar antennas up to 60 mm long. On Dragon-S it is taped to a seat between the two left rings, next to the trough for the battery's wires. Its antenna lies fore and aft in a groove at the guard's left edge. The nearest metal is one small screw of a top guard, 8 mm from the antenna's front end (20 mm was asked). It is 8 mm long and stands across the antenna, so I expect it to matter little. The battery's plug is 28 mm away and the battery 39 mm. The propellers' reach is 15 mm away, the link board's antenna 92 mm and the satellite receiver 124 mm. On Dragon-L it sits on a bracket under the plate's right side. The two antennas cross there, 20 mm or more from the nearest screw, 22 mm from carbon, 23 mm from the battery, 38 mm from the propellers' reach and 92 mm from the link board's antenna.

| Receiver | Flight controller, UART6 pads | Wire |
|---|---|---|
| 5 V | 5 V | 28 AWG, 110 mm on S, 80 mm on L |
| GND | GND | 28 AWG, 110 mm on S, 80 mm on L |
| TX | RX6 | 28 AWG, 110 mm on S, 80 mm on L |
| RX | TX6 | 28 AWG, 110 mm on S, 80 mm on L |

**Wires on Dragon-S that need a length:** the servo's own lead is only about 100 mm long, so it needs a 150 mm extension to the link board. The front motors need all of their 120 mm. The satellite receiver's cable needs about 130 mm to the flight controller, and I found no length in its listing. The battery's lead is 14 AWG wire of about 50 mm with an XT60 plug.

**On Dragon-L,** the servo needs the same 150 mm extension. The motors' own leads are 200 mm long and need about 125 mm. The satellite receiver's cable needs about 180 mm.

### (e) Phone and cradle above the plane of the landing feet (mm)

| Cradle tilt | -90 | -75 | -60 | -45 | **-37** | -30 | -15 | 0 | 15 | 30 | 45 | 55 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dragon-S (20 asked) | 38.1 | 29.8 | 23.9 | 20.9 | **20.5** | 20.8 | 23.8 | 28.1 | 30.3 | 34.7 | 41.0 | 45.9 |
| Dragon-L (20 asked) | 40.6 | 32.3 | 26.4 | 23.4 | **23.0** | 23.3 | 26.3 | 30.6 | 32.8 | 37.2 | 43.5 | 48.4 |

The lowest part is always the cradle, at worst 37 degrees down. The main lens stays 41.8 mm (S) and 44.8 mm (L) up when the camera looks straight down. The rubber balls sag about 1 mm more under the phone. In a hard landing they give further, about 6 mm at 5 g by hand calculation. Among the parts that don't tilt, the hanger is the lowest on Dragon-S, 57.9 mm above the feet. On Dragon-L it is the battery's tray, at 52.9 mm for the Li-ion pack and 52.2 mm for the LiPo, with the strap ends 0.9 mm higher.

**How far Dragon-S can lean on its feet before it falls over** (least over phones of 187 to 230 g and every tilt; 28 asked): 30 degrees forward, 31 over the front right corner, where no leg stands, 42 to the right, 49 over the rear right corner, and 39 backward and to the left. The least over any edge between two feet is 28.5. Its center of gravity is 128 to 136 mm above the ground. **Dragon-L** can lean 42 degrees in every direction, with its center of gravity 108 to 114 mm above the ground.

### (f) Areas for the drag estimate (m2)

Outlines of everything but the propellers, drone and phone level. The seven short-range sensors add 0.0002 at most:

| | Front | Side | Top |
|---|---:|---:|---:|
| S, standard | 0.0280 | 0.0202 | 0.0358 |
| S, standard, without phone and tilting cradle | 0.0175 | 0.0185 | 0.0353 |
| L, standard, Li-ion pack | 0.0246 | 0.0210 | 0.0271 |
| L, standard, LiPo pack | 0.0244 | 0.0215 | 0.0276 |
| L, standard, Li-ion pack, without phone and tilting cradle | 0.0163 | 0.0198 | 0.0247 |
| L, standard, LiPo pack, without phone and tilting cradle | 0.0158 | 0.0203 | 0.0252 |
| Phone and tilting cradle alone | 0.0114 | 0.0019 | 0.0030 |

On Dragon-S, the top guards count as they are drawn, with their gaps open. They and the foam strip are what makes its outline larger than before.

### (g) The phone in the propellers' streams

**Dragon-S:** the phone hangs in the gap between the front and the rear propellers. The table takes each stream as a cylinder of 40 mm radius under its motor, from the blades down to the feet. It says how deep the phone or its cradle reaches into it, and how much of its cross-section that covers.

| Cradle tilt | Each front stream | Each rear stream | Extra thrust to hover, by the 3D tool's rough air model |
|---|---|---|---:|
| level, and up to 20 down or up | free, by 7.6 mm or more | free, by 7.6 mm | 0.3 % at 15 down |
| 30 down | free, by 4.2 mm | free, by 7.6 mm | 1.5 % |
| 45 down | free, by 0.7 mm | free, by 2.8 mm | 3.5 % |
| 50 down | free, by 0.1 mm | free, by 0.7 mm | not run |
| 60 down | touched (0.1 %) | 4.3 mm, 2.1 % | 5.2 % |
| 70 down | free, by 0.3 mm | 8.5 mm, 5.5 % | 6.6 % (front motors 1 % less, rear ones 14 % more) |
| 90 down | free, by 4.8 mm | 14.0 mm, 11.0 % | 7.9 % |
| 50 up | free, by 0.2 mm | free, by 0.7 mm | 3.6 % |

- **What is new here:** the strap round the phone reaches up to 1 mm further into the rear left stream than the phone. The last column was worked out before the strap and the top guards came, and has not been run again.
- **The top guards** cover 15 % of the open circle in each ring, seen from above. Air that speeds past their members pushes them down. By hand, that costs 5 to 6 % of the thrust, so about 8 % more power in hover. That is good to a factor of two. Their top edges are round, which is meant to keep the drag low. Measure it on the motor test rig, with and without a top guard.
- **If the streams are wider:** with 46 mm, a little more than the propeller itself, up to 2.3 % of a front stream is covered at 45 degrees down and 2.8 % at 60. The rear ones have 0.6 % at 45, 5.6 % at 60 and 9.0 % at 70. The camera can still look 20 degrees up or down without touching any stream.
- **What it costs, by hand:** a covered part of a stream costs about 1.1 to 1.5 times its share in thrust. So 70 degrees down costs each rear propeller 6 to 8 %, on top of the guard.
- **How sure:** the depths are measured on the model. The thrust figures are rough, good to about a third. In the tool's model the drone hovers at every tilt, leaning by less than 4 degrees. In the earlier layout, the phone covered 22 to 67 % of each front propeller's circle, and it did not lift beyond 40 degrees. Nothing here has been measured on a motor.
- **A cheap check on the motor test rig:** cut a board of 150 x 72 x 8 mm, about the phone's size, and fix it to the same arm of the rig as the motor, so that the scale feels the push on the board too. Put it where the phone hangs under a rear propeller when the camera looks 70 degrees down. Its middle is 104 mm below the blades and 68 mm to the side of the motor's axis. Its long edges run past the motor, one end reaches 21 mm beyond the axis, and the long edge nearest to the motor is 12 mm lower than the middle. Compare the thrust at the same power with and without the board. I expect 6 to 14 % less. If it is more than 20 %, limit the cradle to 60 degrees down.

**Dragon-L:** the phone hangs ahead of the front propellers' middle and covers part of their circles, as seen from above. The rear ones are free.

| Cradle tilt | Part of each front circle covered | Front thrust lost, by hand | Extra thrust to hover, by the 3D tool's rough air model |
|---|---:|---:|---:|
| level | 5 to 6 % | 2 to 3 % | taken as zero |
| 15 down or up | 9 to 10 % | 4 to 5 % | 0.2 % at 15 down |
| 30 down or up | 12 % | 3 to 7 % | 1.3 % at 30 down |
| 45 down | 15 % | 7 to 9 % | 2.9 % (front motors 4 %) |
| 60 down | 17 % | about 13 % | 3.9 % (front motors 5 %) |
| 70 down | 17 to 18 % | 15 to 16 % | 4.4 % (front motors 6 %) |
| 90 down | 17 to 18 % | not worked out | 4.5 % (front motors 6 %) |
| 50 up | 16 % | 9 to 10 % | 3.5 % (front motors 7 %) |

The two estimates differ by more than a factor of two when the camera looks far down, and neither has been measured. In the tool's model, Dragon-L hovered at every tilt and leaned by less than 7 degrees. That and the last column were worked out with the three-blade propeller of the earlier drawing, and have not been run again. With the two-blade propeller that is drawn now, the tool has only played the scenes in `Try it`, with the phone level.

**The same gap exists on Dragon-L,** with its motors where they are. The same cradle, placed under its middle in the model, stays out of all four streams from 30 up to 30 down. It just touches them at 45 down (1 mm) and reaches 7 mm in at 70 down, which covers 0.3 % of a stream. Here a stream is a cylinder of 79 mm radius, in the same proportion to the propeller as on Dragon-S. The battery, the flow sensor and the stop switch's receiver would need new places for that.

## 3. Checks done on the model

**No parts overlap:** checked with every part in place and through the whole tilt travel, on both drones, on Dragon-L with both packs. The order of assembly was checked too: the tool found no step where a rigid part is blocked. It does not judge parts that are pressed or snapped in, or soft ones such as the straps, the foam and the grip pad.

| Least distance | S | L |
|---|---|---|
| Propeller to its guard ring | 2.0 mm with a 90 mm propeller (the ring is meant to fit this closely) | open propellers |
| Propeller to the guard above it | 6.4 mm at rest, at least 6.1 mm under a push of 20 N (6 asked for both) | no guard |
| Largest ball that gets from above as far as the blades sweep | 9.6 mm (under 10 asked) | - |
| Largest gap from below | 34 mm, not closed on purpose | - |
| Propeller to the nearest other part | 4.7 mm, top rail, behind the ring's lip | 9.4 mm, rear posts |
| Propeller to the battery's straps, their ends and the lead's cap | 13.3, 22.1 and 11.0 mm (10 asked) | more than 18 mm |
| Propeller circle to propeller circle | 18.8 mm side by side, 54.8 mm front to rear | 36.7 mm |
| Propeller to phone and cradle, any tilt | 42.9 mm | 44.9 mm |
| Tilting cradle to the legs, any tilt | 36.4 mm | 12.0 mm, the thumbscrew's knob |
| Tilting cradle to the rubber balls, and to the loose screws that are meant to catch the phone if a ball tears | 5.5 mm | 5.5 mm |
| Tilting cradle to its own upper plate | 14.8 mm | 14.8 mm |
| Tilting cradle to the rest of the airframe | 17.4 mm, the cradle's own front screws | 17.7 mm, the cradle's own rear screws |
| Battery to the nearest metal tip or edge | 5.4 mm, the tips of the scanner's screws (5 asked). The capacitor's round can lies 2.7 mm below the pack, under the rail's floor | - |
| Satellite receiver to the phone | **132 mm** from 70 down to 50 up (150 asked) | 247 mm (200 asked) |
| Link board's antenna to the nearest metal, carbon or battery | 41 mm, battery | 19 mm, the top plate |
| Stop-switch antenna to the nearest metal, carbon or battery | **8 mm**, one small screw of a top guard (20 asked); then 28 mm, the plug | 20 mm, a small screw |
| Share of the open circle in each front ring with a part above it | top guard 15.0 %, link board 7.7 %, 44 mm above the blades, together 21.7 %. Over the rear circles 15.2 %, nearly all of it top guard | nothing above the front circles; the mast over 0.7 % of a rear one |

**Strength, as estimates for one part at a time.** The factor is strength divided by stress.

| Check | Load | Factor (asked) | Bend (allowed) |
|---|---|---|---|
| S guard, knock on the front right ring | 60 N | 4.24 (3) | 0.38 mm (1.5) |
| S guard, knock on the front right ring's outermost point | 60 N | 5.45 (3) | 0.24 mm (1.5) |
| S guard, knock on the front right ring, beside the gap between the two right rings | 60 N | 5.79 (3) | 0.26 mm (1.5) |
| S guard, knock on the front left ring, 15 degrees from the nose | 60 N | 4.83 (3) | 0.36 mm (1.5) |
| S guard, knock on the front right ring, beside the nose | 60 N | 4.16 (3) | 0.36 mm (1.5) |
| S guard, knock on the groove between the two front rings | 60 N | 5.28 (3) | 0.58 mm (1.5) |
| S guard, knock on the front left ring, beside the trough | 60 N | 3.39 (3) | 0.71 mm (1.5) |
| S guard, knock on the rear right ring | 60 N | 3.09 (3) | 0.89 mm (1.5) |
| S guard, hard landing on a corner leg at 5 g | 22.3 N up and 10.9 N aside | 1.56 (1.5) | 2.80 mm (6) |
| S guard, the same on the right leg | 22.3 N up and 10.9 N aside | 1.58 (1.5) | 4.03 mm (6) |
| S top guard, pushed down at its weakest place, of eleven places tried | 20 N | 1.74 (1.5) | 0.62 mm (3) |
| S top rail, a hand pushes down on the scanner | 40 N | 2.04 (2) | 2.63 mm (2.8) |
| S top rail with pack, scanner, link board and tail, hard landing at 5 g | 5 g down and 2.5 g aside | 5.07 (2) | 1.14 mm (3) |
| S top rail, sudden stop at 5 g | 5 g forward | 20.50 (2) | 0.25 mm (3) |
| S top rail, turned over, the pack hanging in its straps at 5 g | 5 g upward | 3.86 (2) | 1.77 mm (3) |
| L arm, landing on two legs at 5 g | 34.6 N up and 17.5 N aside | 2.23 (2) | 4.63 mm (6) |
| L arm, full thrust | 25 N | 6.05 (3) | 1.61 mm (4) |
| L foot, leg socket in that landing | 34.6 N up and 17.5 N aside | 4.79 (2) | 0.19 mm (1.5) |
| L Li-ion tray, pack pushed aside at 5 g | 21.3 N | 2.94 (2) | 2.46 mm (3) |
| L Li-ion tray, knock from below at its rear end | 2 x 17.3 N | 3.60 (2), rough | 0.50 mm (3) |
| L LiPo tray, pack pushed aside at 5 g | 17.1 N | 4.35 (2) | 1.63 mm (3) |
| L LiPo tray, knock from below at its rear end | 2 x 16.4 N | 2.29 (2), rough | 0.66 mm (3) |
| Cradle hanger at 5 g | 13.0 N down and 6.5 N aside | 5.12 (2) | 2.85 mm (3) |
| Cradle jaw, clamped | 100 N along the screw for 200 hours | 1.91 (1.5) | 2.16 mm (2.5) |
| Cradle frame, clamped | 100 N along the screw for 200 hours | 1.82 (1.5) | 1.81 mm (2.5) |

**The knocks:** the asked factor is 3 at 60 N, which is 1.5 at 120 N. The tool works in proportion, so the factor at 120 N is half of the one in the table. The bend must stay under 1.5 mm, so that at least half a millimeter of the 2.0 mm between ring and blade tips stays.

**The clamp's two parts** were also checked with the print standing in the two other directions. The least factors are 1.79 for the frame and 1.79 for the jaw.

**These checks look at the guard alone.** The carbon plate it is screwed to carries part of a landing: by my own estimate, the guard's corner then sees only 34 to 56 % of the stress. So the screws between the two matter. The two landing checks stand little above the 1.5 asked.

The two knocks on the trays are limited by buckling: a thin brace bows out sideways. The tool calls those two results rough.

These checks leave out fatigue, cold, crashes and vibration, and only the clamp was checked in every print direction. From the side and from above, Dragon-S's rings and top guards are meant to keep hands off the propellers. Two ways in are left: from below, where the gaps are up to 34 mm, and a fingertip pressed into a gap of a top guard, which can still reach the blades. On Dragon-L the propellers are open on all sides.

**What the newer parts are meant to do:**

- **Top guards on Dragon-S:** keep hands, straps and wires out of the propellers from above. Their members are 1.0 to 1.3 mm wide and 5 to 8 mm deep, with round top edges, so they block little air. They run straight from spoke to spoke. A curved strip would roll over under a finger, and that strains it more than bending. Each drops onto its ring with three pegs and two screws, and comes off the same way for a propeller change.
- **Foam strip round Dragon-S's rings:** softens a knock against a person or a wall. No check counts on it.
- **The plate's fourth arm on Dragon-S:** ties the front right corner to the plate like the other three, so a knock there bends the ring less.
- **Trough between the two left rings, with its hook-and-loop tie and the lead cap:** keeps the battery's lead, the plug and the balance plug beside the rings. The cap clicks over the trough and stays 11 mm from the propellers' reach. It is meant to keep every wire away from them even if the tie comes off.
- **Strap loops:** hold the loose ends of the battery's straps down on the pack, 22 mm from the propellers' reach. Cut each end off 10 mm behind its loop.
- **Window liners and braided sleeves, on both drones:** keep wires off the carbon's cut edges. Carbon conducts, and a wire that rubs through on it would short the battery.
- **Stop tube and spring on the cradle's thumbscrew:** limit what a hand can put on the phone. The knob comes to stand on the frame's tube. From then on the spring alone presses the jaw, with about 28 N on a 150 mm phone, however hard the knob is turned. Firm turning by hand, about 0.25 N m, gives about 400 N along the screw, but only through knob, tube, bridge and nut. Both numbers are hand calculations.
- **Strap round the phone and both tubes:** a second hold. It is meant to keep the phone in the cradle if a jaw or a hook breaks.
- **Key at the cradle's pivot:** the frame goes on only from below, past a flat, so it is meant to stay on the hanger even if the pivot's screw is lost. A locknut sets the play there, and the screw passes the nut's nylon ring by two threads.
- **Pillars of the top rail on Dragon-S:** hold the pack in front and behind, and carry the deck above it, so the scanner and the link board don't rest on the pack. The two straps hold the pack down.
- **Washers under the heads and nuts that press on printed nylon:** spread the load, so the clamp doesn't fade as the nylon creeps. A bare M3 head at 0.6 N m presses with about 59 MPa, and PA12 gives way near 48. With a 7 mm washer it is about 33 MPa, and 22 MPa at 0.4 N m, the torque to use.
- **Metal sleeves in Dragon-L's motor feet:** the motor screws clamp sleeve, carbon and motor, and no nylon, so they are meant to stay tight. On Dragon-S the motor screws still clamp a printed pad between plate and motor. Try them before the first flight of each day.
- **Battery tray on Dragon-L:** holds the pack in a trough with two straps, and is meant to take a first knock from below or from the side before the pack does. Under a LiPo pack its floor is closed, with foam all over it. It is no armor: the pack's front and rear ends are open, and a crash can still hurt the cells. The phone hangs lower than the tray at every tilt, so on a high stone the phone would touch first.
- **Ties on Dragon-L:** two on each arm hold the motor's wires in notches, and more keep the battery's wires and the balance plug out of the propellers' reach.

## 4. Parts to have made

Prices are **my own rough estimates, not quotes**. The low end is an overseas hobby service, the high end a one-off from a US shop. The one real price I found is $53.42 for a single 85 x 83 x 1 mm carbon part at SendCutSend. Upload the files for real quotes.

### Dragon-S, about $185 to $680

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Base plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 29.6 | $30 to $100 | `plates_dxf/base_plate.dxf` |
| Guard frame | PA12 | MJF or SLS | 1 | 103.9 | $49 to $175 | `prints/guard.stl`, `.step` |
| Top guard | PA12 | MJF or SLS | 4 | 8.7 | $6 to $24 | `prints/top_guard.stl`, `.step` |
| Top rail | PA12 | MJF or SLS | 1 | 22.4 | $12 to $45 | `prints/rail.stl`, `.step` |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 13.0 | $8 to $31 | `prints/hanger.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 11.1 | $7 to $28 | `prints/cradle_frame.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 7.8 | $6 to $22 | `prints/cradle_jaw.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Lead cap | PA12 | MJF or SLS | 1 | 2.6 | $4 to $14 | `prints/lead_cap.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.6 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 0.5 | $3 to $11 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $11 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.7 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Window liners, two sizes | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.4 | $3 to $11 | `prints/window_liner_middle.*`, `window_liner_rear.*` |
| Strap loop | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.2 | $3 to $10 | `prints/strap_loop.stl`, `.step` |
| Carbon tube (5 mm outside, 3 mm inside, 141 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 2.7 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm | cut with scissors | 1 | 0.8 | $2 | |

### Dragon-L, about $205 to $800

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Arm | Carbon fiber plate, 0/90 weave | 5 mm plate, CNC router or waterjet | 4 | 20.1 | $12 to $45 | `plates_dxf/arm.dxf` |
| Bottom plate | Carbon fiber plate, 0/90 weave | 2.5 mm plate, CNC router or waterjet | 1 | 38.0 | $25 to $90 | `plates_dxf/bottom_plate.dxf` |
| Top plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 18.3 | $18 to $75 | `plates_dxf/top_plate.dxf` |
| Clamp plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 7.8 | $10 to $55 | `plates_dxf/clamp_plate.dxf` |
| Motor foot | PA12 | MJF or SLS | 4 | 5.9 | $5 to $19 | `prints/foot.stl`, `.step` |
| Battery tray, for one of the two packs | PA12 | MJF or SLS | 1 | 20.2 | $12 to $42 | `prints/battery_tray_li_ion.*` or `battery_tray_lipo.*` (25.6 g) |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 13.0 | $8 to $31 | `prints/hanger.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 11.1 | $7 to $28 | `prints/cradle_frame.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 7.8 | $6 to $22 | `prints/cradle_jaw.stl`, `.step` |
| Sky mast | PA12 | MJF or SLS | 1 | 6.5 | $5 to $20 | `prints/sky_mast.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Link bracket | PA12 | MJF or SLS | 1 | 3.5 | $4 to $16 | `prints/link_bracket.stl`, `.step` |
| Receiver bracket | PA12 | MJF or SLS | 1 | 1.7 | $3 to $13 | `prints/receiver_bracket.stl`, `.step` |
| Nose pod | PA12 | MJF or SLS | 1 | 1.4 | $3 to $12 | `prints/nose_pod.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.8 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 1.0 | $3 to $12 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $11 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.7 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Window liner | TPU 90A | MJF or SLS (or FDM, solid) | 1 | 0.4 | $3 to $11 | `prints/window_liner.stl`, `.step` |
| Carbon tube (8 mm outside, 6 mm inside, 124 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 4.2 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm (2 mm under a LiPo pack) | cut with scissors | 1 | 1.0 | $2 | |

**Both drones with one cradle: about $350 to $1,325.**

- **Plates:** outlines are at finished size, all on one layer (`CUT`), with no engraving. The cutter allows for its own tool. Ask for 0/90 weave with the fibers along the long side, and for sealed or sanded edges.
- **PA12 prints:** MJF or SLS, standard finish, black or dyed. No supports and no special direction. The 1.4 and 1.7 mm holes are pilots for M1.6 and M2 screws, which cut their own thread. The top guards' members are 1.0 mm wide, which is the least that the print services I looked at allow for this nylon. The hanger and Dragon-L's sky mast each have one tiny spot that is only about 0.5 mm thick, and Dragon-S's guard has a few crevices of about 0.5 mm, so a service may flag them.
- **Soft prints:** TPU of about 90A.

## 5. Screws and standoffs to buy

Counts are exact and include one cradle in each column. Buy about 20 % spare.

| Fastener | Dragon-S | Dragon-L |
|---|---:|---:|
| Cable tie, 2.5 x 100 mm, nylon, black | - | 8 |
| M1.6 x 4 socket-head screw, 3 mm head, for the short-range sensors only | 14 | 14 |
| M2 hex nut | 4 | - |
| M2 nylon hex nut | 4 | 4 |
| M2 nylon-insert locknut | - | 2 |
| M2 x 12 button-head screw, class 10.9 | 4 | - |
| M2 x 20 aluminum standoff, female threads, 3.5 mm | - | 3 |
| M2 x 4 button-head screw, class 10.9 | 3 | - |
| M2 x 6 button-head screw, class 10.9 | 2 | 8 |
| M2 x 8 button-head screw, class 10.9 | 27 | 4 |
| M2 x 8 button-head screw, class 10.9, with a dry nylon patch on its thread | 24 | - |
| M2 x 8 nylon pan-head screw | 4 | 4 |
| M3 clearance spacer, aluminum, 5 mm outside, 3 mm long | - | 16 |
| M3 clearance spacer, aluminum, 5 mm outside, 7 mm long | - | 3 |
| M3 flat washer, 7 mm outside, 0.5 mm thick, steel | - | 20 |
| M3 hex nut | - | 4 |
| M3 nylon hex nut | 2 | 2 |
| M3 nylon-insert locknut | 6 | 17 |
| M3 round aluminum spacer without thread, 6 mm outside, 4 mm long | 4 | - |
| M3 x 10 button-head screw, class 10.9 | 2 | 8 |
| M3 x 12 button-head screw, class 10.9 | - | 2 |
| M3 x 12 button-head screw, class 10.9, with a dry nylon patch on its thread | - | 16 |
| M3 x 12 hex-head screw, threaded to the head | 1 | 1 |
| M3 x 14 button-head screw, class 10.9 | 2 | - |
| M3 x 16 button-head screw, class 10.9 | 2 | 9 |
| M3 x 25 nylon button-head screw with one nylon nut and a 9 mm washer | 2 | 2 |
| M3 x 35 aluminum standoff, female threads, 5 mm round | - | 7 |
| M3 x 35 thumbscrew with a 10 mm knurled plastic head | 1 | 1 |
| M3 x 40 button-head screw, class 10.9 | - | 4 |
| M3 x 8 button-head screw, class 10.9 | - | 6 |
| M5 nylon-insert locknut for a propeller | - | 4 |
| Shim washer 3 x 4.5 x 0.5 mm | 1 | 1 |

Screws "with a dry nylon patch" have a patch of nylon on their thread that holds them, sold as "nylon patch" or "self-locking" screws. They hold the motors on both drones and the propellers on Dragon-S. Use no liquid threadlocker on them or on any other screw that touches plastic. It can crack polycarbonate propellers and attack other plastics. The top guards' screws cut their own thread in the ring and need neither.

The metal sleeves for Dragon-L's feet are M3 clearance spacers of 5 mm outside, 3.2 mm inside and 3 mm length, for example Harwin R30-6200314.

## 6. Other bought parts

### Dragon-S

| Item | Qty | Each (g) |
|---|---:|---:|
| iPhone Pro (no case; 187 to 211 g fits) | 1 | 211.0 |
| Battery (4S LiPo battery, 1800 mAh, 75C or more, XT60 plug, at most 107 x 36 x 29 mm) | 1 | 205.0 |
| Motor (EMAX ECO II 2004, propeller held by two M2 screws) | 4 | 18.0 |
| Scanning distance sensor (LDROBOT STL-27L, with its cable) | 1 | 46.0 |
| Flight controller (All-in-one flight controller and 4-in-1 speed controller, 33 x 33 mm, M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Link board (Dragon Link circuit board, 42 x 44 mm, four M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Tilt servo (KST X08H Plus digital servo, 8 mm thick, with its arm and screws) | 1 | 9.5 |
| Propeller (90 mm three-blade ducted propeller for two M2 screws, two of each direction) | 4 | 2.3 |
| Battery lead (XT60 with a short lead of 14 AWG wire) | 1 | 9.0 |
| Option: short-range obstacle sensor (board, 13 x 11 x 1 mm, with a VL53L7CX and a 4-pin JST-SH side socket) | 7 | 1.2 |
| Satellite receiver (HGLRC M100-5883) | 1 | 7.7 |
| Remote ID module (Remote ID broadcast module, about 30 x 20 x 8 mm) | 1 | 5.0 |
| Foam strip (Soft foam tape, self-adhesive, 10 mm thick, 12 mm wide: four pieces of 72 mm and four of 54 mm) | 8 | 0.4 |
| Battery strap (Hook-and-loop battery strap, 12 mm wide, 300 mm long, rubber-lined) | 2 | 1.5 |
| Capacitor (Low-ESR capacitor, 35 V, 470 uF, 10 x 16 mm) | 1 | 3.0 |
| Damper ball (Silicone gimbal damper ball, about 11 mm, 6 mm neck, about 0.55 N/mm) | 4 | 0.6 |
| Stop-switch receiver (RadioMaster RP1 V2, 2.4 GHz ExpressLRS; size rough) | 1 | 2.2 |
| Flow and range sensor (MicoAir MTF-02P) | 1 | 1.5 |
| Phone strap (Back-to-back hook-and-loop tape, 10 mm wide, 220 mm long) | 1 | 1.4 |
| Clamp spring (Compression spring, stainless steel, 1 mm wire, 8 mm outside, 10 mm long, about 5 turns) | 1 | 0.7 |
| Receiver antenna (2.4 GHz T antenna on a 65 mm lead, comes with the receiver) | 1 | 0.5 |
| Servo arm | 1 | 0.4 |
| Bearing (MR63ZZ ball bearing, 3 x 6 x 2.5 mm) | 1 | 0.3 |
| Silicone pad (Self-adhesive silicone bumper, 8 mm across, 2 mm thick) | 2 | 0.1 |

### Dragon-L

| Item | Qty | Each (g) |
|---|---:|---:|
| Battery (6S1P Li-ion, 4500 mAh, six 21700 cells rated 45 A, at most 75 x 65 x 43 mm, XT60) | 1 | 434.0 |
| Motor (EMAX ECO II 2807, 1300KV) | 4 | 54.0 |
| iPhone Pro (no case; 187 to 211 g fits) | 1 | 211.0 |
| Scanning distance sensor (LDROBOT STL-27L, with its cable) | 1 | 46.0 |
| Flight stack (30.5 mm flight stack: 4-in-1 speed controller 55 A, 6S, with a 37 mm flight controller) | 1 | 24.0 |
| Propeller (Gemfan 7042 two-blade propeller, 7 x 4.2 inch, 5 mm hole) | 4 | 5.5 |
| Battery lead (XT60 with a short lead of 12 AWG wire) | 1 | 14.0 |
| Link board (Dragon Link circuit board, 42 x 44 mm, four M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Tilt servo (KST X08H Plus digital servo, 8 mm thick, with its arm and screws) | 1 | 9.5 |
| Option: short-range obstacle sensor (board, 13 x 11 x 1 mm, with a VL53L7CX and a 4-pin JST-SH side socket) | 7 | 1.2 |
| Flow and range sensor (MicoAir MTF-01P) | 1 | 8.0 |
| Satellite receiver (Matek SAM-M10Q) | 1 | 7.5 |
| Battery strap (Hook-and-loop battery strap, 16 mm wide, 300 mm long, rubber-lined) | 2 | 2.6 |
| Capacitor (Low-ESR capacitor, 35 V, 1000 uF, 12.5 x 20 mm) | 1 | 5.0 |
| Remote ID module (Remote ID broadcast module, about 30 x 20 x 8 mm) | 1 | 5.0 |
| Stop-switch receiver (RadioMaster RP3 V2, 2.4 GHz ExpressLRS; size rough) | 1 | 4.1 |
| Damper ball (Silicone gimbal damper ball, about 11 mm, 6 mm neck, about 0.55 N/mm) | 4 | 0.6 |
| Phone strap (Back-to-back hook-and-loop tape, 10 mm wide, 220 mm long) | 1 | 1.4 |
| Receiver antenna (2.4 GHz T antenna on a 65 mm lead, comes with the receiver) | 2 | 0.5 |
| Clamp spring (Compression spring, stainless steel, 1 mm wire, 8 mm outside, 10 mm long, about 5 turns) | 1 | 0.7 |
| Servo arm | 1 | 0.4 |
| Bearing (MR63ZZ ball bearing, 3 x 6 x 2.5 mm) | 1 | 0.3 |
| Silicone pad (Self-adhesive silicone bumper, 8 mm across, 2 mm thick) | 2 | 0.1 |

Also needed: sensor cables as in 2(d) if you fit the short-range sensors, slow epoxy, flexible glue, medium threadlocker (only where metal meets metal), foam tape, a 150 mm servo extension lead for each drone, silicone wire (14 AWG for S's battery lead, 12 AWG for L's, 28 AWG for the stop switch's receiver), braided sleeve 6 and 8 mm wide for every wire that crosses a carbon edge, wet sandpaper of 240 grit and a dust mask, solder, hook-and-loop ties, a balance charger, a battery bag that is meant to resist fire, and a current limiter with XT60 plugs for the first power-up.

**Batteries:** Dragon-S flies on one kind only, a 4S LiPo with 1800 mAh, 75C or more and an XT60 plug, at most 107 x 36 x 29 mm. Dragon-L takes a 6S1P Li-ion pack of 4500 mAh from cells rated 45 A, or as an option a 6S LiPo with 2200 mAh, 70C or more and an XT60 plug (349 g), at most 110 x 36 x 46 mm, on its own tray. Not every pack of the right capacity fits Dragon-S: section 10 lists some that do and some that don't.

## 7. Order of assembly

The `Build it` tab shows each step moving, with notes. The propellers go on in the last step, and the battery stays unplugged whenever hands are at the drone.

### Dragon-S

1. Put the pivot screw into the hanger
2. Set the servo to its middle
3. Strap the servo into the hanger
4. Push the arm onto the servo
5. Glue the two tubes into the frame
6. Press in the clamp nut
7. Glue in the soft pads
8. Push the frame up onto the pivot
9. Close the bearing side
10. Load the upper plate
11. Hang it on the four rubber balls
12. Smooth the plate's edges and line its windows
13. Stick the nut bar on the base plate
14. Set the guard on the base plate
15. Screw in the four motors
16. Screw the guard to the plate
17. Glue in the legs
18. Stick the flow sensor under the tail
19. Solder the wires to the flight controller
20. Set the flight controller in the middle
21. Tape in the stop switch's receiver
22. Screw the six sensors into the guard (option)
23. Fit the small parts on the top rail
24. Mount the link board on the deck
25. Put the scanner on the deck
26. Screw the rail on the plate
27. Connect the sensors
28. Hang the cradle under the middle
29. Stick the foam round the rings
30. Test it with the propellers off
31. Put the phone in
32. Strap on the battery
33. Check the balance
34. Check the screws
35. Last, the propellers and their guards
36. Before each flight
37. Start it from 4 m away

### Dragon-L

1. Put the pivot screw into the hanger
2. Set the servo to its middle
3. Strap the servo into the hanger
4. Push the arm onto the servo
5. Glue the two tubes into the frame
6. Press in the clamp nut
7. Glue in the soft pads
8. Push the frame up onto the pivot
9. Close the bearing side
10. Load the upper plate
11. Hang it on the four rubber balls
12. Smooth the carbon edges and line the window
13. Clamp the arms between the plates
14. Screw a motor and a foot to each arm
15. Glue in the legs
16. Stick the nut bar on the bottom plate
17. Add the three tail posts
18. Stick the flow sensor under the plate
19. Fit the stop switch's receiver
20. Screw the battery tray under the plate
21. Solder the battery lead and the capacitor
22. Lower the electronics stack on
23. Stand the link board up in front
24. Fit the nose frame
25. Screw on the four corner sensors (option)
26. Put the scanner on the top plate
27. Connect the sensors
28. Close it with the top plate
29. Fit the parts on the mast
30. Try your phone in the cradle
31. Hang the cradle under the nose
32. Test it with the propellers off
33. Put the phone in
34. Strap on the battery
35. Check the balance
36. Check the screws
37. Last, the propellers
38. Before each flight
39. Start it from 9 m away

### Moving the cradle from Dragon-S to Dragon-L

The cradle is built once, with Dragon-S. Nothing in it is glued to a drone. To move it, undo this:

1. The battery: the lead cap, its plug, then the two straps, and slide the pack out to the left.
2. The phone: open its strap, turn the thumbscrew back by nine turns, no more, and take it out. Leave the jaw, its spring and the thumbscrew on the cradle. On Dragon-L, a leg stands in the way of taking that screw out or putting it in.
3. The servo's plug, at its extension lead, and the tie that holds the cable. The extension stays with Dragon-S.
4. The two front M3 x 14 screws, from above, through the two slots in the battery's floor. Use a long 2 mm key that leans outward, past the deck.
5. The two rear M3 x 16 screws, from below, with a 100 mm long 2 mm hex key through the small holes in the cradle's lower plate. They stay in the cradle. Their nuts stay on the drone, in the nut bar.
6. Lower the cradle until its two loose safety screws are out of the plate. The four 4 mm spacers stay with Dragon-S.

It goes onto Dragon-L in the reverse order, without spacers. The same rear screws then end 6.5 mm above their nuts, so lead no cable over them. Dragon-L needs its own nose sensor's frame, nut bar with two locknuts, and two M3 x 12 screws, which are in its lists. The M3 x 14 ones are only for Dragon-S. Enter the same servo correction in Dragon-L's settings, and repeat the bench test with the propellers off. Dragon-S cannot do its job meanwhile.

### Checks before flying

- **Before each flight, with the battery unplugged:** the battery's wires and the balance plug lie under their tie, and on S the lead cap is on. Both battery straps are tight, with their loose ends held. The strap round the phone is closed, and the thumbscrew's knob stands on its tube. On S the four top guards are screwed down. No propeller is cracked, and the scanner's window is clean.
- **Then in this order:** switch "Land now" on at the pocket switch. The flight controller is meant to refuse to start the motors while it is on. Put the phone in while the battery is still unplugged. Plug in the battery. Set up the flight in the app and press *Ready to fly*. Step back 4 m (S) or 9 m (L) and keep everybody else as far away: the app starts only when it sees all of you at that distance. Switch "Land now" off, and start by voice or by raising both arms. Never press Start with a hand at the drone. After a landing, switch "Land now" on before anybody walks up to it.
- **Before the first flight of each day, unplugged:** try every motor screw with the key, and every propeller screw (S) or propeller nut (L). None of them may turn.
- **Now and then:** the cradle's four M3 screws, and the two of Dragon-L's mast, press on printed nylon without washers. They sit in locknuts, so tighten them only until they are snug, about 0.3 N m.

### What can still hurt somebody

- **Dragon-S's propellers from below:** the gaps there are up to 34 mm, and stay open on purpose. **From above,** a fingertip pressed into a gap of a top guard can still reach the blades.
- **Dragon-L's propellers** are open on all sides, and they cut deeply.
- **A fall on a person,** from either drone.
- **A battery that is pierced, crushed or shorted** can burn.
- **Nothing sees what is above the drone,** unless you build in the upward short-range sensor.

## 8. Where the design misses what was asked

| Asked | Got | Why |
|---|---|---|
| S take-off mass 739 g, L 1,350 g | 912 g and 1,400 g with their wires (the models: 895 g and 1,382 g) | See 2(a) |
| 40 g or less for all changes to S after the safety review | 72 g | The top guards alone take 36.8 g, and the stiffer rings 14 g: see 2(a) |
| S top guards cover about 12 % of the propeller circle | 15 %, at 36.8 g | The members can't get thinner in this nylon, and wider gaps would let a 10 mm ball through |
| Cradle 26 to 30 g | 56.0 g | The hanger has to stay stiff behind the balls, and frame, jaw and thumbscrew are laid out for 100 N |
| S guard with plate 95 g | 133.5 g, and 36.8 g for the top guards | The guard also holds the legs, six sensor seats, the trough for the battery's wires and the receiver's antenna, and a knock of 60 N may bend it by less than 1.5 mm |
| Height about 150 mm | S 233 mm, L 229 mm | The legs must keep the phone off the ground at every tilt, and the scanner stands on top |
| S footprint 216 x 216 mm | 255 x 274 mm | The front and the rear propellers stand 144 mm apart, so the phone fits between their streams, and the foam strip adds 10 mm all round |
| S satellite receiver 150 mm from the phone | 132 mm | The phone hangs under the middle. To reach 150 mm, the receiver would have to stand in the scanner's beam |
| S stop-switch antenna 20 mm from metal | 8 mm, one small screw of a top guard | The top guard needs a screw there. It is short and stands across the antenna. The bench test shows whether the switch still answers |
| S phone at most 8 mm deep in a propeller's stream at 70 degrees down | 8.5 mm | The strap round the phone |
| S legs at all four corners | three corners and the right side | A front right leg would stand in the ultra-wide picture. The feet stand further out now, so the drone falls over at 28.5 degrees or more in every direction |
| L battery tray that protects the pack | only against a first knock | The pack's two ends stay open, so it can slide in |
| L up-travel close to 60 degrees | 55 | The servo's strap meets the upper cradle tube at 58 |
| 145 degrees of travel | 120 used | The servo's limit, see 2(c) |
| S ultra-wide picture held level while the drone leans | not quite clean even at level: clean from 2 degrees down | The foam strip and the front right corner's screws are above the lens. The main picture is clean up to a lean of 16.5 degrees |

## 9. Check before you order

- **Scanner:** the place of its three screw holes is scaled from the maker's drawing. Measure the real part before you order `rail` (S) or `top_plate` (L): the two ears beside the cable 46.8 mm apart, the third 31.9 mm behind the line between them.
- **Servo:** the screw lugs' position is an assumption. Measure yours.
- **Phone corners:** a 14 mm corner radius is assumed, and the jaws hold only there. Print the outline at full size and lay your phone on it.
- **Phone length:** the cradle's frame is drawn for a phone 150 mm long, like the 16 Pro and the 17 Pro. For a 15 Pro, set the phone's length to 146.6 mm before you order `cradle_frame`, or file 3 mm off its stop tube. That tube sets how hard the phone is pressed.
- **The clamp's spring:** I worked out 8 N per millimeter for a spring of 1 mm wire, 8 mm across and 10 mm long, and found no source that confirms it. Press yours down by 1 mm on a kitchen scale: it should read about 0.8 kg.
- **Thin soft parts:** Dragon-S's two strap loops have walls of 0.6 to 0.8 mm, because there is no room for more, and the liners of the plates' windows have walls and lips of about 1 mm. All are printed in soft TPU. Ask the print house whether it takes them. A rubber band can hold a strap's loose end instead of a loop, but don't leave out the liners.
- **Rubber balls:** 0.55 N/mm each is assumed. That gives a bounce of about 12 Hz with the hanger's own bend. Stiffer balls raise it.
- **L bottom plate:** 2.5 mm carbon is less common than 2 or 3 mm. A 3 mm plate has not been checked in the model.
- **Stop-switch receivers:** their sizes and antenna lengths are rough. Measure them before you order the guard (S) or the receiver's bracket (L), which hold the antennas.
- **Pack sizes:** Dragon-S's bay takes one 4S LiPo of at most 107 x 36 x 29 mm. That is also the largest one that keeps every metal part 5 mm away from it. Measure your pack before you order `rail`. Dragon-L's trays leave 0.8 mm on each side of a pack 43 mm (Li-ion) or 36 mm (LiPo) wide.
- **Compass on Dragon-S:** the phone's magnets hang 132 mm or more from the middle of the satellite receiver with its compass. With the propellers off and the phone in, tilt the cradle through its travel and watch the heading. If it moves by more than about 5 degrees, tell the flight software not to rely on the compass alone.
- **Not reachable from this session:** `www.waveshare.com`, `www.kst-servo-shop.de`, `kstservos.com`, `sendcutsend.com` and `all3dp.com`. They would have to be allowed in the session's network settings to check the points above and the prices.

## 10. Sources

- Servo: [KST X08H Plus data sheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X08H_Plus_V6.0_Technical_Specifcation_2c0e6b3f-2790-48ed-af3e-f073ece7d97a.pdf?v=1739340129), [Hyperflight](https://www.hyperflight.co.uk/products.asp?code=KST-X08H-PLUS&name=kst-x08h-plus-servo-5-3kg-cm-0-09s-9-0g-8mm), [Rotorama](https://www.rotorama.com/product/kst-x08h-plus-9-5g-0-09s-5-3kg)
- Servo's own lead, about 100 mm: [BuddyRC](https://www.buddyrc.com/products/kst-x08h-plus-digital-servo-8-4v-0-09s-5-3kg-cm-73oz-in), [servodatabase](https://servodatabase.com/servo/kst/x08h-plus)
- Dragon-S's motor leads, 24 AWG, 120 mm: [EMAX manual at Rotorama](https://www.rotorama.com/assets/docs/8d174e681997ba83d9a4f01c556df0d1/46711-1/emax-eco-ii-2004-3000kv-manual-en.pdf), [Baltic Drones](https://balticdrones.eu/products/motor-emax-ecoii-2004-3000kv)
- Dragon-L's motor leads, 18 AWG, 200 mm: [EMAX manual at Rotorama](https://www.rotorama.com/assets/docs/af1a6b7b7aa519058f4be979a30a3bcb/46221-1/emax-eco-ii-2807-1300kv-manual-en.pdf)
- Servo's sister model with 15 teeth: [KST X08 V6.0 data sheet](https://cdn.shopify.com/s/files/1/0759/8009/files/X08_V6.0.pdf)
- Stop-switch receiver: [RadioMaster RP1 V2 at GetFPV](https://www.getfpv.com/radios/radio-accessories/radiomaster-rp1-v2-expresslrs-2-4ghz-nano-receiver-w-65mm-ufl-t-antenna.html)
- Phone sizes: [Apple](https://support.apple.com/en-us/121031)
- 4S LiPo packs of 1800 mAh that fit Dragon-S, by the sizes in their listings: [Tattu Funfly 100C](https://modelixracing.com/en/gens-ace/1000960-tattu-funfly-series-1800-mha-148v-100c-4s1p-with-xt60-taa18004s10x6.html) (107 x 35 x 29 mm, 206 g), Tattu 75C (106 x 36 x 25 mm, 202 g; [BuddyRC](https://www.buddyrc.com/products/tattu-75c-1800mah-4s-14-8v-fpv-lipo-battery), [Nassau](https://nassaunationalcable.com/products/tattu-1800mah-4s1p-14-8v-75c-lipo-battery-pack-with-xt60-plug)), [SLS XTRON 50C/100C](https://www.stefansliposhop.de/en/batteries/sls-xtron/sls-xtron-50c/sls-xtron-1800mah-4s1p-14-8v-50c-100c::2143.html) (107 x 34 x 28 mm, 204 g)
- Packs that do not fit: [CNHL MiniStar 120C](https://chinahobbyline.com/products/cnhl-ministar-series-1800mah-14-8v-4s-120c-lipo-battery-with-xt60-plug) (86 x 38.5 x 34 mm), [Tattu R-Line V3](https://www.adorama.com/tattu-r-line-v3-1800mah-14-8v-120c-4s1p-lipo-battery-xt60/p/tarc18004s1p) (78 x 39 x 38 mm), [Lumenier 95C](https://www.getfpv.com/lumenier/lumenier-1800mah-4s-95c-lipo-battery-xt60.html) (35 x 32 mm, 230 g)
- XT60 plug: [GetFPV](https://www.getfpv.com/amass-xt60h-power-connectors-male-female-5-sets-10-pcs.html), [iFuturetech](https://ifuturetech.org/product/amass-xt60h-female-connector-with-housing/). 14 AWG silicone wire, 3.5 mm outside: [ProtoSupplies](https://protosupplies.com/product/silicone-wire-14awg-ultra-flexible/)
- Dragon-L's propeller, polycarbonate, 5 mm hole, about 5.5 g: [GetFPV](https://www.getfpv.com/propellers/mini-quad-propellers/gemfan-flash-7042-durable-2-blade-black-set-of-4.html), [Pyrodrone](https://pyrodrone.com/products/gemfan-flash-7042-durable-2-blade-choose-color). Its motor: [GetFPV](https://www.getfpv.com/motors/mini-quad-motors/emax-eco-ii-2807-1300kv-motor.html)
- Metal sleeves for Dragon-L's feet: [Harwin R30-6200314 at DigiKey](https://www.digikey.ca/en/products/detail/harwin-inc/R30-6200314/3906352)
- Thinnest walls for nylon prints: [JLC3DP](https://jlc3dp.com/capabilities/3d-printing-service/multi-jet-fusion), [JLCPCB's help page](https://3D.jlcpcb.com/help/article/200-PA12-HP-Nylon), [Protolabs](https://www.protolabs.com/resources/design-tips/how-to-design-for-nylon-3d-printing/)
- Scanner: [RobotShop](https://robotshop.com/products/ldrobot-dtof-lidar-stl-27l), [manual](https://cdn.robotshop.com/media/L/Ldr/RB-Ldr-10/pdf/ldrobot-dtof-lidar-stl-27l-manual.pdf), [data sheet](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf)
- 300 mm sensor cable: [Adafruit 5384](https://www.adafruit.com/products/5384), [Pololu 5521](https://www.pololu.com/product/5521). 400 mm: [Adafruit 5385](https://www.adafruit.com/products/5385), [The Pi Hut](https://thepihut.com/products/stemma-qt-qwiic-jst-sh-4-pin-cable-400mm-long)
- Carbon price example and stocked thicknesses, seen only as a search summary: [SendCutSend](https://sendcutsend.com/materials/carbon-fiber/)
