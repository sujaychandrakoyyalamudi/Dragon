# Parts, prices and budget

Prices are what the research for this project found in December 2026 (shops and links are in
[research/propulsion-parts.md](research/propulsion-parts.md) and
[research/avionics-and-prior-art.md](research/avionics-and-prior-art.md)). Check each at checkout.
**[est]** marks a price I could not look up and had to estimate.

Three things move the total more than anything else:

- **Frame parts have no quotes yet.** The carbon plates and printed parts are priced from one real quote for
  one small plate and from rules of thumb. Upload the files in `hardware/cad/` to two or three services before
  you decide anything.
- **A 25 % duty on drone parts starts on 9 February 2027.** Order before then if you can.
- **Parts ordered from China to the US carry an import charge of about a third.** It is included for the
  circuit boards and not for the frame parts.

## 1. What it adds up to

| | Dragon-S | Dragon-L |
|---|---:|---:|
| Motors, propellers, flight electronics, scanner, sensors, receiver, two batteries (sections 3 and 4) | $509 | $626 |
| Frame parts: carbon plates, printed parts, tubes, screws (section 6) | $165 to $530 | $225 to $780 |
| **This drone without the shared items** | **$675 to $1,040** | **$850 to $1,410** |

| Shared by both drones (section 5) | |
|---|---:|
| Circuit boards for both drones: two link boards assembled, with import charge. The ring's sensor boards stay bare (section 5) | $315 |
| Cables and small parts for the boards | $20 |
| Remote ID module, moved between the drones | $89 |
| Stop switch: pocket handset with its two cells | $98 |
| Charger, 100 W USB-C adapter and cable | $85 |
| Fire-resistant battery bag, plug adapter | $15 |
| **Shared items** | **$622** |

**Both drones: about $2,150 to $3,070.** With one phone cradle moved between the drones instead of two:
about $2,070 to $2,880. The budget you named was $900 to $1,500.

Why it is over: the budget was set before the drones had to see obstacles and find their own way back. That
part costs about $495 for the first drone (circuit boards $335 with cables, scanning LiDAR about $160) and
$160 for the second. The stop switch adds $140 and Remote ID, which the law requires, $89.

## 2. Options

| Option | You get | Cost | Notes |
|---|---|---:|---|
| **A. Dragon-S first** (my recommendation) | the small drone, complete, and every shared item | **$1,295 to $1,660**; with the first and third saving in section 7 about $1,235 to $1,600 | The better drone to learn on: ring guards, low speed, little more than half the weight of Dragon-L. Everything shared is then paid for and proven |
| ... then Dragon-L later | the large drone | $850 to $1,410 more; $770 to $1,220 if it shares the cradle | Order its motors, batteries and electronics before 9 February 2027 even if you build it later |
| **B. Both now** | both drones | $2,070 to $3,070 | One order of frame parts and one of circuit boards is the cheapest way to get both |
| **C. Dragon-L first** | the large drone and every shared item | $1,470 to $2,030 | Not what I would start with as someone new to drones: open 7-inch propellers and three times the speed |
| **D. Bench set first** | flight controller, satellite receiver, flow sensor, stop switch, and a bought radio board with two bought sensor boards | about $330 | No flying. You load the settings, pair the app, try the stop switch and see the sensors work before the circuit boards ($315) and the frames are ordered. All of it except about $65 goes into Dragon-S afterwards. Section 8 |

Option D combines with A or B: it only changes the order in which the money is spent.

**Chosen: option A, Dragon-S first.** Dragon-L is designed to the same level and follows later.

### What to order for Dragon-S, and when

| When | What | About |
|---|---|---:|
| 1. Now | Stop switch (handset, cells, RP1 receiver), flight controller, satellite receiver, flow sensor. Optional: the two bench-only items of section 8, to try the link firmware before the boards arrive | $265 to $330 |
| 2. Now, after someone who designs circuit boards has looked at the list in hardware/pcb/README.md, section 9 | The circuit boards, with the link boards' parts only (the ring's sensor boards stay bare, section 5). They take two to three weeks | $315 |
| 3. Now | Quotes for the frame parts from two or three services | free |
| 4. After the flight controller, the app and the stop switch work together on the desk | Motors, propellers, servo, scanner, two LiPo batteries, charger, battery bag, cables, Remote ID module, small parts | $550 |
| 5. After the quotes | Frame parts for Dragon-S with the one phone cradle, tubes, screws | $165 to $530 |

That is $1,295 to $1,660 in all. The Mac's charger and the plain board finish take about $60 off.

If you are sure that you will build Dragon-L, its motors, batteries, flight electronics and LiDAR ($626) are
likely to cost more after 9 February 2027, when the 25 % duty on drone parts starts. Its frame parts can wait.

## 3. Dragon-S

| Part | Qty | Price | Source |
|---|---:|---:|---|
| Motor EMAX ECO II 2004 3000KV | 4 | $53.60 | EMAX USA, $13.40 each |
| Propellers Gemfan D90S-3 (or HQ DT90x3), one set fitted and two spare | 3 sets | $11.97 | $3.99 a set; out of stock at two shops when checked |
| Flight controller with speed controllers, MicoAir743v2-AIO-45A | 1 | $104.99 | Pyrodrone |
| Satellite receiver and compass, HGLRC M100-5883 | 1 | $20.49 | RaceDayQuads |
| Flow and height sensor, MicoAir MTF-02P | 1 | $21.99 | Pyrodrone |
| Tilt servo for the cradle, KST X08H Plus | 1 | $39.99 | KST |
| Scanning LiDAR, LDROBOT STL-27L | 1 | $160 | [est]. By day it is the only sensor that sees to the sides and behind |
| Stop-switch receiver, RadioMaster RP1 V2 (ExpressLRS 2.4 GHz) | 1 | $18.99 | RadioMaster |
| microSD card for the flight log | 1 | $8 | [est] |
| Battery: 4S 1800 mAh LiPo, 100C, about 205 g, XT60 plug | 2 | $54 | [est] $27 each. The standard pack: about 4 minutes of filming each, with thrust to spare |
| Battery lead with plug, capacitor 470 uF 35 V, two straps, four damper balls, bearing | 1 set | $15 | [est] |
| **Dragon-S without frame parts** | | **$509** | |

**The long pack is an option, and it waits for the first flights.** The Auline 4S1P 3000 mAh Li-ion pack
(18650 cells, XT30 plug, $54.99 at GetFPV) gives about 7 minutes of filming instead of 4. But the drone came out
about 100 g heavier than planned, and this pack then holds only 1.4 to 1.5 times the drone's weight in thrust. By
the model that is enough for calm, mild days in places below about 1,000 m: wind to 5 m/s, pack at 15 C or
warmer. The first flights show the hover current. If a calm hover on a half-used LiPo pack takes less than 19 A
(model: 16.9 A), the long pack is worth buying. `ardupilot/README.md`, "Which pack for Dragon-S", has the comparison.

## 4. Dragon-L

| Part | Qty | Price | Source |
|---|---:|---:|---|
| Motor EMAX ECO II 2807 1300KV | 4 | $77.96 | EMAX USA, $19.49 each |
| Propellers Gemfan 7042 two-blade, one set fitted and one spare | 2 sets | $9.98 | RaceDayQuads |
| Propellers HQ 7x3.5x3 for windy days | 1 set | $4.99 | Pyrodrone |
| Flight controller and 55 A speed controller, MicoAir743v2 stack | 1 | $122.99 | Pyrodrone |
| Satellite receiver and compass, Matek SAM-M10Q-5883 | 1 | $40.99 | RaceDayQuads |
| Flow and height sensor, MicoAir MTF-01P | 1 | $41.99 | Pyrodrone |
| Tilt servo for the cradle, KST X08H Plus | 1 | $39.99 | KST. Not needed if the cradle is shared |
| Scanning LiDAR, LDROBOT STL-27L | 1 | $160 | [est] |
| Stop-switch receiver, RadioMaster RP3 V2 | 1 | $21 | RadioMaster, $19.99 to $22.99 |
| microSD card for the flight log | 1 | $8 | [est] |
| Main battery: Flywoo 6S1P 4500 mAh Li-ion (21700 cells, XT60) | 1 | $49.99 | Flywoo; three left when checked |
| Second battery: CNHL G+Plus 6S 2200 mAh LiPo, 70C | 1 | $27.99 | CNHL, global warehouse |
| Battery lead with plug, capacitor 1000 uF 35 V, two straps, four damper balls, bearing | 1 set | $20 | [est] |
| **Dragon-L without frame parts** | | **$626** | |

## 5. Shared

| Part | Price | Notes |
|---|---:|---|
| Circuit boards, one order: 5 panels, 2 of them assembled with the link board's parts only | $315 | [est] Range $260 to $390. It gives two link boards (no spare); the sixteen sensor boards in the panels stay bare. The order is the same size for one drone or two. Details and the order steps: [hardware/pcb/README.md](../hardware/pcb/README.md) |
| LiDAR lead, headers | $20 | [est] List in hardware/pcb/README.md, section 4 |
| Remote ID module, Dronetag BS | $89 | One module, moved between the drones. Its serial number goes into your FAA registration |
| Stop-switch handset, RadioMaster Pocket (ExpressLRS 2.4 GHz) with two 18650 cells | $98 | Handset $60 to $82. Any ExpressLRS 2.4 GHz handset with two switches does the job |
| Charger ISDT 608PD | $40 | $36.99 to $42.99 |
| 100 W USB-C adapter and 5 A cable | $45 | [est]. Not needed if your Mac's charger gives 60 W or more |
| Fire-resistant battery bag, XT60 to XT30 adapter | $15 | [est] |
| **Shared** | **$622** | |

**The ring of close-range sensors is an option, and I would leave it out of the first order.** Its sensor
(ST VL53L7CX) reaches 0.2 to 0.5 m in daylight and 0.8 to 2 m in the dark, by its maker's data sheet. Outdoors
by day that is a last-moment net at crawling speed; indoors and at dusk it is a real all-round sensor.

| Ring option | Cost | Notes |
|---|---:|---|
| Sensor boards assembled with the first board order | about $215 more, and $15 of cables for each drone | [est] Sixteen boards: seven for each drone and two spare |
| Sensor boards as an order of their own, later | about $345, and $15 of cables for each drone | [est] The files for it are in `hardware/pcb/tof-pod/fab/panel-of-8/` |
| A ring with the stronger sister sensor (ST VL53L8CX) | not designed | By its data sheet 1.5 to 2.85 m in the same daylight, with a narrower view: eight around instead of six, a new small board and a changed driver. **Decided by the owner on 27 December 2026: the ring waits for the bench test.** Try one of each outdoors (bench set, section 8), then choose between this ring, the present one and none |

Not in any sum: the phone, tools (section 9), shipping, sales tax, and spares beyond the propellers. One spare
motor of each type ($33) and spare legs are worth having.

## 6. Frame parts

The list of plates, printed parts, tubes and screws, with files and masses, is in
[hardware/cad/README.md](../hardware/cad/README.md), sections 4 to 6.

| | Dragon-S | Dragon-L |
|---|---:|---:|
| Carbon plates, cut to the drawings | $30 to $100 (one plate) | $100 to $400 (four arms, three plates) |
| Printed parts in PA12 and TPU | $105 to $400 | $95 to $350 |
| Carbon tubes, screws, standoffs | $30 | $30 |
| **Frame parts** | **$165 to $530** | **$225 to $780** |

The low end is an overseas service, the high end a one-off from a US shop. The phone cradle is $40 to $145 of
each sum; you need only one if you move it between the drones. These figures are **not quotes**.

## 7. Ways to spend less

| Saving | Amount | What you give up |
|---|---:|---|
| Charge from your Mac's USB-C charger | $45 | Nothing, if it gives 60 W or more |
| One cradle and one servo for both drones | $80 to $185 | A few minutes to move the cradle from one drone to the other |
| Circuit boards with the plain finish | $15 | [est] Nothing that matters here |
| HGLRC satellite receiver on Dragon-L too | $20 | I found no test that shows the Matek to be better |
| LD19 LiDAR instead of the STL-27L | about $85 for each drone | A quarter of the points and less reach in sunlight: thin things are found late or not at all. Since the scanner is the sensor that everything rests on by day, I would not |
| No LiDAR | $160 for each drone | By day the drone then sees only where the camera looks. Only for flying in the open, well away from anything |
| No second battery | $27 and $28 | Dragon-S: a lower wind rating and no flying below about 10 °C. Dragon-L: rated wind 10 m/s instead of 13 |

I would not save on: the stop switch, the scanner, Remote ID, the battery bag, or the motors.

## 8. The bench set (option D)

| Part | Price | Used later |
|---|---:|---|
| MicoAir743v2-AIO-45A flight controller | $104.99 | Dragon-S |
| HGLRC M100-5883 and MicoAir MTF-02P | $42.48 | Dragon-S |
| RadioMaster Pocket with cells, RP1 V2 receiver | $117 | both drones |
| Seeed XIAO ESP32-S3 | $10 | [est]. Bench only |
| TCA9548A board and two bought sensor boards with cables: one VL53L7CX and, to compare them in daylight, one VL53L8CX | $55 | [est]. Bench only |
| **Bench set** | **about $330** | |

The link firmware has a build for the XIAO ([firmware/link/README.md](../firmware/link/README.md)). With this
set and no propellers you can load ArduPilot and the settings, pair the phone, see the app's checks before
take-off, try the stop switch, and watch an obstacle sensor work. The link firmware reads the VL53L7CX; the
VL53L8CX needs its seller's own example program.

## 9. Tools

The list is in the [build guide](build-guide.md), section 2: about $120 to $190 if you own none of it.
