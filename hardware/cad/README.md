# Dragon airframes: CAD, parts and numbers

Two camera drones that carry an iPhone Pro in a tilting cradle: **Dragon-S** (small, guarded propellers) and **Dragon-L** (7-inch propellers, for wind). Nothing here has been built or flown. Every number comes from the CAD model, and every strength result is an estimate. Someone qualified should check these files before you order parts or fly.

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

**Frame.** Dragon-S: one 2 mm carbon plate under a printed four-ring guard, with a printed battery rail on top. Dragon-L: four 5 mm carbon arms clamped between a 2.5 mm bottom plate and a 2 mm clamp plate, with a 2 mm top plate on aluminum standoffs. The legs are carbon tubes. The cradle is the same unit on both and moves over with four screws.

| | Dragon-S | Dragon-L |
|---|---|---|
| Overall size, width x length x height | 218 x 244 x 198 mm | 331 x 352 x 249 mm with the scanner, 225 mm high without |
| Circles the propellers sweep | inside the guard | 390 x 390 mm |
| Motors, from the center | 54 mm ahead/behind and 54 mm aside | 106 mm and 106 mm |
| Take-off mass, Li-ion pack | 778 g | 1,369 g (1,305 g without the scanner) |
| Take-off mass, LiPo pack | 774 g | 1,283 g (1,218 g without the scanner) |

## 2. Numbers for the simulator, the firmware and the app

Body axes: x forward, y right, z down. The origin is the center of the four motors at the height of the main plate's top face. The propeller discs are at z = -0.0226 m (S) and -0.0310 m (L).

### (a) Mass, line by line (g)

| Item | S planned | S in CAD | L planned | L in CAD |
|---|---:|---:|---:|---:|
| Frame: plates, guard or feet, rail, mast, brackets, standoffs | 110 | **126.9** | 215 | 193.8 |
| Legs with tips | 12 | 12.9 | 25 | 21.0 |
| Flight and speed controller | 10 | 10.0 | 24 | 24.0 |
| Satellite receiver | 7.7 | 7.7 | 10.5 | 7.5 |
| Flow and range sensor | 1.5 | 1.5 | 8 | 8.0 |
| Link board | 10 | 10.0 | 10 | 10.0 |
| Seven sensor boards with screws and part of each cable | 18 | 10.2 | 18 | 10.2 |
| Tilt servo with its arm | 9.5 | 9.9 | 9.5 | 9.9 |
| Cradle without servo and phone (L: with its plate or boom) | 26 | **48.5** | 45 | 48.5 |
| Scanner and its stand | - | - | 57 | 64.0 |
| Remote ID module | 5 | 5.0 | 5 | 5.0 |
| Wiring (CAD: the capacitor only) | 10 | 3.0 | 15 | 5.0 |
| Battery lead, straps, screws and nuts | 17 | **29.2** | 20 | **68.0** |
| Small parts (CAD: the grip pad only) | 5 | 0.9 | 5 | 3.4 |
| Motors | 72 | 72.0 | 216 | 216.0 |
| Propellers with their screws or nuts | 9.2 | 11.3 | 22 | 29.6 |
| Phone | 211 | 211.0 | 211 | 211.0 |
| Li-ion pack | 208 | 208.0 | 434 | 434.0 |
| **Total with the Li-ion pack** | **742** | **778** | **1,350** | **1,369** |
| LiPo pack instead | 205 | 205.0 | 349 | 349.0 |
| **Total with the LiPo pack** | **739** | **774** | **1,265** | **1,283** |

Wires, the rest of the sensor cables, glue and tape are not drawn. Expect about 15 to 20 g more on the scale, on either drone.

**Dragon-S is 36 g over the plan.** The cradle adds 22.5 g, the frame 16.9 g, and the screws, lead and straps 12.2 g. Lines that are not fully drawn take 18.9 g off again. Its three heaviest structural items:

| Item | Mass | Lighter version | Would it still pass? |
|---|---:|---|---|
| 1. Guard frame | 79.6 g | ring walls 1.4 mm instead of 1.6: 4.7 g less | **No.** The knock test passes (2.10), but the hard landing fails at 1.40 against 1.5. At 1.2 mm (9.6 g less) both fail, at 1.47 and 1.35. |
| 2. Base plate | 26.2 g | 1.5 mm instead of 2: 6.5 g less | **Not known.** No stress check covers this plate. It would keep about 42 % of its stiffness in bending. |
| 3. Legs with tips | 12.9 g | 10 mm shorter: 0.8 g less | **Strong enough, but too short.** The phone's ground clearance would drop from 17.6 to 7.6 mm, below the 15 mm asked for. |

Next come the battery rail (12.8 g, no stress check of its own) and the cradle's hanger (12.7 g). The hanger already bends 2.94 mm of the 3 mm allowed, so it cannot get lighter.

### (b) Center of gravity and inertia, phone level

| Case | Mass (kg) | CG forward (mm) | right | down | Ixx roll (kg m2) | Iyy pitch | Izz yaw | Ixz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| S, Li-ion | 0.7781 | 0.0 | 1.3 | 1.4 | 0.00334 | 0.00453 | 0.00418 | -0.00154 |
| S, LiPo | 0.7743 | 0.1 | 1.3 | 0.4 | 0.00337 | 0.00469 | 0.00418 | -0.00159 |
| S, Li-ion, scanner option | 0.8314 | 1.9 | 1.2 | -3.4 | 0.00363 | 0.00487 | 0.00425 | -0.00143 |
| L, Li-ion | 1.3690 | -0.1 | 0.8 | -20.0 | 0.00843 | 0.01393 | 0.01495 | -0.00377 |
| L, LiPo | 1.2825 | 0.1 | 0.8 | -17.2 | 0.00814 | 0.01423 | 0.01529 | -0.00380 |
| L, Li-ion, no scanner | 1.3050 | -0.6 | 0.8 | -16.6 | 0.00807 | 0.01357 | 0.01491 | -0.00382 |
| L, LiPo, no scanner | 1.2184 | -0.4 | 0.9 | -13.4 | 0.00776 | 0.01384 | 0.01526 | -0.00385 |

Moments are about the center of gravity. Ixz is the tensor element (minus the sum of m x z). Ixy and Iyz are below 0.00013.

| Where the pack sits | Its center behind the motors' center | Its front end | Mark on the drone | 1 mm of pack moves the CG by |
|---|---:|---:|---|---:|
| S, Li-ion (77 x 70 x 21 mm) | 49.5 mm | 11 mm behind | engraved line "Li-ion" | 0.27 mm |
| S, LiPo (95 x 36 x 30 mm) | 50.3 mm | 2.8 mm behind | engraved line "LiPo" | 0.26 mm |
| L, Li-ion (75 x 65 x 43 mm) | 57.5 mm | 20 mm behind | notches in the plate's sides | 0.32 mm |
| L, LiPo (110 x 36 x 46 mm) | 71 mm | 16 mm behind | two small holes | 0.27 mm |

Without the scanner, move either Dragon-L pack 2 mm forward. A 187 g phone (15 Pro) shifts the CG about 2 mm aft on both drones, so the packs can stay on their marks.

### (c) Cradle travel, its drive, and what the lenses see

**Travel: 90 degrees down to 55 degrees up on both drones.** The parts stay clear up to 57 degrees. At 58 the servo's strap touches the upper cradle tube.

**Drive: direct, 1:1.** The servo sits on the tilt axis and its arm screws straight onto the cradle's hub plate. There is no link and no gear.

**The full 145 degrees are not certain.** KST lists 120 degrees for pulses of 1000 to 2000 microseconds. The full travel needs about 900 to 2100, which I could not confirm. Test that before you fit the arm. If the servo stops at 120 degrees, use this part of the travel:

| | Travel to pick | Cradle angle at 1500 us | Why |
|---|---|---|---|
| Dragon-S | 75 down to 45 up | 15 down | It leans 40 degrees at most, so 45 up keeps the picture level. At 75 down the main lens still sees straight below. |
| Dragon-L | 65 down to 55 up | 5 down | Wind needs the up travel: it leans 31 degrees at 15 m/s and peaks near 50. At 65 down the lower edge of the main picture is 3 degrees short of straight below. |

The arm fits only on the servo's teeth, so the real middle can be a few degrees off. Correct that in the settings.

**Lens fields used:** 72 x 44 degrees for the 24 mm main lens, 106 x 74 for the 13 mm ultra-wide. "In" means how far a part reaches into the picture from its edge.

| Cradle tilt, drone level | S main | S ultra-wide | L main | L ultra-wide |
|---|---|---|---|---|
| level | clear | clear | clear | clear |
| 30 down | clear | leg tip 7.4 in | clear | clear |
| 60 down | clear | leg tip 14.2 in | clear | leg tip 1.2 in |
| 90 down | clear | clear | clear | leg tip 4.8 in |
| 20 up | clear | clear | clear | propeller 5.3 in |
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

| Port | Direction (forward, right, down) | Clockwise from the nose | S position | S socket edge | S roll | L position | L socket edge | L roll |
|---|---|---:|---|---|---:|---|---|---:|
| 0 nose | 1, 0, 0 | 0 | 0.0771, 0, -0.0030 | up | 0 | 0.1371, 0, -0.0095 | up | 0 |
| 1 front right | 0.5, 0.866, 0 | 60 | 0.0823, 0.1030, -0.0160 | **down** | **180** | 0.1175, 0.1260, 0.0225 | up | 0 |
| 2 rear right | -0.5, 0.866, 0 | 120 | -0.0823, 0.1030, -0.0160 | **down** | **180** | -0.1175, 0.1260, 0.0225 | up | 0 |
| 3 tail | -1, 0, 0 | 180 | -0.1341, 0, -0.0328 | up | 0 | -0.1611, 0, -0.0388 | up | 0 |
| 4 rear left | -0.5, -0.866, 0 | 240 | -0.0823, -0.1030, -0.0160 | **down** | **180** | -0.1175, -0.1260, 0.0225 | up | 0 |
| 5 front left | 0.5, -0.866, 0 | 300 | 0.0823, -0.1030, -0.0160 | **down** | **180** | 0.1175, -0.1260, 0.0225 | up | 0 |
| 6 upward | 0, 0, -1 | - | -0.1288, -0.0204, -0.0656 | to the nose | - | -0.1559, -0.0214, -0.0866 | to the nose | - |

- **Rolled boards:** only the four corner boards on Dragon-S, by 180 degrees. The guard's lip is right above them, and a cable leaving upward would cross the propeller's inlet.
- **View:** all seven 74 x 74 degree fields are clear on both drones at every cradle tilt. The closest parts are the guard at the S nose sensor (4.3 degrees outside the field) and the propeller tips at the four L corner sensors (1.1 degrees outside).
- No sensor board looks down. The flow and range sensor does that.
- **Cables:** S needs 200 mm for ports 0 and 1, and 300 mm for the other five. L needs 200 mm for ports 0, 1 and 5, and 300 mm for the other four.

| Other positions | S | L |
|---|---|---|
| Scanner, middle of its base | option: 0.0295, 0, -0.0614 | 0.0110, 0, -0.0834 |
| Scan plane, looking all round (height assumed, about 18 mm above the base) | z about -0.079 | z about -0.101 |
| Scanner's cable side | right | nose |
| Highest other part, below the scan plane | z -0.0734 | z -0.0945 |
| Cradle tilt axis | 0.0400, -, 0.0620 | 0.1000, -, 0.0625 |
| Main lens, cradle level | 0.0633, 0.0414, 0.0836 | 0.1233, 0.0414, 0.0841 |
| Ultra-wide lens, cradle level | 0.0633, 0.0510, 0.0670 | 0.1233, 0.0510, 0.0675 |
| Satellite receiver | -0.1170, -0.0020, -0.0660 | -0.1440, -0.0020, -0.0885 |
| Flow sensor, looking down | -0.0425, 0, 0.0085 | -0.0985, 0, 0.0195 |
| Flight controller | -0.0140, 0, -0.0055 | 0, 0, -0.0200 |
| Link board | 0.0295, 0, -0.0410, flat, parts up | 0.0495, 0, -0.0280, upright, parts to the tail |
| Link board's antenna edge | left | up |
| Link board's edge with ports 0 to 3 and the servo | nose | right |
| Link board's USB edge | right | down, over a window in the plate |

The scanner is standard on Dragon-L. On Dragon-S the same plate fits as an option on four M2 x 15 nylon posts. It adds 53 g, covers the link board's two buttons, and needs the Li-ion pack 7.5 mm further back.

### (e) Phone and cradle above the plane of the landing feet (mm)

| Cradle tilt | -90 | -75 | -60 | -45 | **-37** | -30 | -15 | 0 | 15 | 30 | 45 | 55 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Dragon-S (15 asked) | 35.5 | 27.1 | 21.1 | 18.0 | **17.6** | 17.9 | 20.8 | 26.2 | 28.6 | 32.9 | 39.2 | 44.4 |
| Dragon-L (20 asked) | 41.0 | 32.6 | 26.6 | 23.5 | **23.1** | 23.4 | 26.3 | 31.7 | 34.1 | 38.4 | 44.7 | 49.9 |

The lowest part is always the cradle, at worst 37 degrees down. The main lens stays 39.2 mm (S) and 44.8 mm (L) up when the camera looks straight down. The rubber balls sag about 1 mm more under the phone. In a hard landing they give further, about 6 mm at 5 g by hand calculation.

### (f) Areas for the drag estimate (m2)

Outlines of everything but the propellers, drone and phone level:

| | Front | Side | Top |
|---|---:|---:|---:|
| S, whole drone | 0.0220 | 0.0146 | 0.0256 |
| S, without phone and tilting cradle | 0.0118 | 0.0130 | 0.0247 |
| L, whole drone with the scanner | 0.0252 | 0.0191 | 0.0272 |
| L, whole drone without the scanner | 0.0241 | 0.0169 | 0.0271 |
| L, without phone and tilting cradle | 0.0150 | 0.0180 | 0.0250 |
| Phone and tilting cradle alone | 0.0111 | 0.0018 | 0.0028 |

## 3. Checks done on the model

**No parts overlap:** checked with every part in place and through the whole tilt travel on both drones, and at rest with both LiPo packs and the S scanner option.

| Least distance | S | L |
|---|---|---|
| Propeller to its guard ring | 1.8 mm (the ring is meant to fit this closely) | open propellers |
| Propeller to the nearest other part | 2.7 mm, battery rail (behind the ring's lip); next 8.0 mm | 9.3 mm, rear posts |
| Propeller circle to propeller circle | 18.8 mm | 36.7 mm |
| Propeller to phone and cradle, any tilt | 36 mm | 44 mm |
| Tilting cradle to the legs, any tilt | 13.7 mm | 20.8 mm |
| Tilting cradle to the rubber balls, and to the loose screws that are meant to catch the phone if a ball tears | 5.5 mm | 5.5 mm |
| Tilting cradle to its own upper plate | 14.8 mm | 14.8 mm |
| Tilting cradle to the rest of the airframe | 17.4 mm | 17.7 mm |
| Satellite receiver to the phone | 169 mm | 255 mm |
| Link board's antenna to the nearest metal, carbon or battery | 26 mm | 16 mm |

**Strength, as estimates for one part at a time.** The factor is strength divided by stress.

| Check | Load | Factor (asked) | Bend (allowed) |
|---|---|---|---|
| S guard, knock on a bumper post | 60 N inward | 2.79 (1.5) | 0.88 mm (6) |
| S guard, hard landing on two legs at 5 g | 18.9 N up and 9.3 N aside on one leg | 1.85 (1.5) | 2.47 mm (6) |
| L arm, landing on two legs at 5 g | 33.5 N up and 17 N aside | 3.11 (2) | 4.44 mm (6) |
| L arm, full thrust | 25 N | 4.50 (3) | 1.59 mm (4) |
| L foot, leg socket in that landing | 33.5 N up and 17 N aside | 4.81 (2) | 0.20 mm (1.5) |
| Cradle hanger at 5 g | 12.3 N down and 6.2 N aside | 4.54 (2) | 2.94 mm (3) |
| Cradle jaw, clamped | 20 N clamp, 5 N pull | 3.68 (2) | 1.32 mm (1.5) |
| Cradle frame, clamped | 20 N clamp, 5 N pull | 3.31 (2) | 0.96 mm (1.5) |

These checks leave out fatigue, cold, print direction, crashes and vibration. The guard should keep fingers out of the propellers from the side, but it is open above and below.

## 4. Parts to have made

Prices are **my own rough estimates, not quotes**. The low end is an overseas hobby service, the high end a one-off from a US shop. The one real price I found is $53.42 for a single 85 x 83 x 1 mm carbon part at SendCutSend. Upload the files for real quotes.

### Dragon-S, about $135 to $500

| Part | Material | Thickness or process | Qty | Each (g) | Price each, my estimate (USD) | Files |
|---|---|---|---:|---:|---:|---|
| Base plate | Carbon fiber plate, 0/90 weave | 2 mm plate, CNC router or waterjet | 1 | 26.2 | $30 to $100 | `plates_dxf/base_plate.dxf` |
| Guard frame | PA12 | MJF or SLS | 1 | 79.6 | $38 to $136 | `prints/guard.stl`, `.step` |
| Battery rail | PA12 | MJF or SLS | 1 | 12.8 | $8 to $30 | `prints/rail.stl`, `.step` |
| Hanger (cradle) | PA12 | MJF or SLS | 1 | 12.7 | $8 to $30 | `prints/hanger.stl`, `.step` |
| Cradle frame (cradle) | PA12 | MJF or SLS | 1 | 9.7 | $7 to $25 | `prints/cradle_frame.stl`, `.step` |
| Sky mast | PA12 | MJF or SLS | 1 | 6.4 | $5 to $20 | `prints/sky_mast.stl`, `.step` |
| Sliding jaw (cradle) | PA12 | MJF or SLS | 1 | 5.3 | $5 to $18 | `prints/cradle_jaw.stl`, `.step` |
| Upper damper plate (cradle) | PA12 | MJF or SLS | 1 | 3.6 | $4 to $16 | `prints/cradle_plate.stl`, `.step` |
| Nose pod | PA12 | MJF or SLS | 1 | 1.1 | $3 to $12 | `prints/nose_pod.stl`, `.step` |
| Nut bar | PA12 | MJF or SLS | 1 | 0.8 | $3 to $11 | `prints/nut_bar.stl`, `.step` |
| Servo strap (cradle) | PA12 | MJF or SLS | 1 | 0.2 | $3 to $10 | `prints/servo_strap.stl`, `.step` |
| Leg tip | TPU 90A | MJF or SLS (or FDM, solid) | 4 | 0.7 | $3 to $11 | `prints/leg_tip.stl`, `.step` |
| Camera-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.9 | $3 to $12 | `prints/pad_camera_high.*`, `pad_camera_low.*` (a mirrored pair) |
| Port-end pad (cradle) | TPU 90A | MJF or SLS (or FDM, solid) | 2 | 0.8 | $3 to $11 | `prints/pad_port.stl`, `.step` |
| Carbon tube (5 mm outside, 3 mm inside, 132 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 4 | 2.6 | tube $5 to $15 | |
| Carbon tube (4 mm outside, 3 mm inside, 154.5 mm long) | Carbon fiber tube | sawn from a 1 m or 0.5 m tube | 2 | 1.3 | tube $5 to $15 | |
| Grip pad | Neoprene foam, 1 mm | cut with scissors | 1 | 0.9 | $2 | |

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

The cradle ($40 to $145) is in both sums, but you need only one. **Both drones with one cradle: about $290 to $1,105.** The sums leave out shipping and the carbon tubes. The high end would take most of the whole budget for both drones, so get quotes for one combined order.

- **Plates:** outlines are at finished size, all on one layer (`CUT`), with no engraving. The cutter allows for its own tool. Ask for 0/90 weave with the fibers along the long side, and for sealed or sanded edges.
- **PA12 prints:** MJF or SLS, standard finish, black or dyed. No supports and no special direction. The 1.4 and 1.7 mm holes are pilots for M1.6 and M2 screws, which cut their own thread.
- **Soft prints:** TPU of about 90A.

## 5. Screws and standoffs to buy

Counts are exact and include one cradle in each column. Buy about 20 % spare.

| Fastener | Dragon-S | Dragon-L |
|---|---:|---:|
| M1.6 x 4 socket-head screw, 3 mm head | 14 | 14 |
| M2 hex nut | 4 | - |
| M2 nylon hex nut | 4 | 4 |
| M2 x 12 button-head screw, class 10.9 | 4 | - |
| M2 x 6 button-head screw, class 10.9 | 2 | 2 |
| M2 x 8 button-head screw, class 10.9 | 34 | 2 |
| M2 x 8 nylon pan-head screw | 4 | 4 |
| M3 clearance spacer, aluminum, 5 x 7 mm | - | 3 |
| M3 hex nut | 1 | 5 |
| M3 nylon hex nut | 2 | 2 |
| M3 nylon-insert locknut | 9 | 12 |
| M3 x 10 button-head screw, class 10.9 | 4 | 6 |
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
| Flight controller (All-in-one flight controller and 4-in-1 speed controller, 33 x 33 mm, M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Link board (Dragon Link circuit board, 42 x 44 mm, four M2 holes on a 25.5 mm square) | 1 | 10.0 |
| Tilt servo (KST X08H Plus digital servo, 8 mm thick, with its arm and screws) | 1 | 9.5 |
| Propeller (90 mm three-blade ducted propeller for two M2 screws, two of each direction) | 4 | 2.3 |
| Obstacle sensor (Obstacle sensor board, 13 x 11 x 1 mm, with a VL53L7CX and a 4-pin JST-SH side socket) | 7 | 1.2 |
| Satellite receiver (HGLRC M100-5883) | 1 | 7.7 |
| Battery lead (XT30 with a short lead) | 1 | 6.0 |
| Remote ID module (Remote ID broadcast module, about 30 x 20 x 8 mm) | 1 | 5.0 |
| Battery strap (Hook-and-loop battery strap, 12 mm wide, 250 mm long, rubber-lined) | 2 | 1.6 |
| Capacitor (Low-ESR capacitor, 35 V, 470 uF, 10 x 16 mm) | 1 | 3.0 |
| Damper ball (Silicone gimbal damper ball, about 11 mm, 6 mm neck, about 0.55 N/mm) | 4 | 0.6 |
| Flow and range sensor (MicoAir MTF-02P) | 1 | 1.5 |
| Servo arm | 1 | 0.4 |
| Bearing (MR63ZZ ball bearing, 3 x 6 x 2.5 mm) | 1 | 0.3 |
| Silicone pad (Self-adhesive silicone bumper, 8 mm across, 2 mm thick) | 2 | 0.1 |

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

Also needed: sensor cables as in 2(d), slow epoxy, flexible glue, medium threadlocker, foam tape, 18 AWG (S) and 14 AWG (L) silicone wire, solder, cable ties, a balance charger, a battery bag that is meant to resist fire, and a current limiter for the first power-up. The second packs are a 4S 1800 mAh LiPo (S, 205 g) and a 6S 2200 mAh LiPo (L, 349 g).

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
15. Screw down the four leg blocks
16. Glue in the legs
17. Solder the wires to the flight controller
18. Slide the flight controller into place
19. Stick the flow sensor under the plate
20. Fit the nose sensor
21. Screw the four side sensors on
22. Build the mast on the battery rail
23. Mount the link board on the rail
24. Bolt the rail onto the guard
25. Connect the sensors
26. Hang the cradle under the nose
27. Test it with the propellers off
28. Screw on the propellers
29. Thread the straps and stick on the grip pad
30. Put the phone in
31. Strap on the battery
32. Check the balance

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

## 8. Where the design misses what was asked

| Asked | Got | Why |
|---|---|---|
| S take-off mass 742 g, L 1,350 g | 778 g and 1,369 g | See 2(a) |
| Cradle 26 to 30 g | 48.5 g | The hanger has to stay stiff behind the balls, and the phone is held at both ends |
| S guard with plate 95 g | 105.8 g | Thinner walls fail the landing check |
| Height about 150 mm | S 198 mm, L 225 mm (249 with the scanner) | The legs must keep the phone off the ground at every tilt |
| S footprint 216 x 216 mm | 218 x 244 mm | The tail mast keeps the satellite receiver away from the phone |
| Propellers 5 mm from the body | S battery rail 2.7 mm | The guard's ring lies between them |
| L up-travel close to 60 degrees | 55 | The servo's strap meets the upper cradle tube at 58 |
| 145 degrees of travel | perhaps only 120 | Servo limit, see 2(c) |

## 9. Check before you order

- **Scanner:** the maker's drawing could not be read. Check its hole pattern and the height of its scan plane on the real part before printing `lidar_plate`.
- **Servo:** the screw lugs' position is an assumption. Measure yours.
- **Phone corners:** a 14 mm corner radius is assumed, and the jaws hold only there. Print the outline at full size and lay your phone on it.
- **Rubber balls:** 0.55 N/mm each is assumed. That gives a bounce of about 12 Hz with the hanger's own bend. Stiffer balls raise it.
- **L bottom plate:** 2.5 mm carbon is less common than 2 or 3 mm. A 3 mm plate has not been checked in the model.
- **S Li-ion pack:** it covers about 20 % of each rear propeller's circle, 12 mm above the rings (LiPo about 5 %). The lost thrust is not modelled.
- **Not reachable from this session:** `www.waveshare.com`, `www.kst-servo-shop.de`, `kstservos.com`, `sendcutsend.com` and `all3dp.com`. They would have to be allowed in the session's network settings to check the points above and the prices.

## 10. Sources

- Servo: [KST X08H Plus data sheet](https://cdn.shopify.com/s/files/1/0570/1766/3541/files/X08H_Plus_V6.0_Technical_Specifcation_2c0e6b3f-2790-48ed-af3e-f073ece7d97a.pdf?v=1739340129), [Hyperflight](https://www.hyperflight.co.uk/products.asp?code=KST-X08H-PLUS&name=kst-x08h-plus-servo-5-3kg-cm-0-09s-9-0g-8mm), [Rotorama](https://www.rotorama.com/product/kst-x08h-plus-9-5g-0-09s-5-3kg)
- Phone sizes: [Apple](https://support.apple.com/en-us/121031)
- Scanner: [RobotShop](https://robotshop.com/products/ldrobot-dtof-lidar-stl-27l), [manual](https://cdn.robotshop.com/media/L/Ldr/RB-Ldr-10/pdf/ldrobot-dtof-lidar-stl-27l-manual.pdf), [data sheet](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf)
- 300 mm sensor cable: [Adafruit 5384](https://www.adafruit.com/products/5384), [Pololu 5521](https://www.pololu.com/product/5521)
- Carbon price example and stocked thicknesses, seen only as a search summary: [SendCutSend](https://sendcutsend.com/materials/carbon-fiber/)
