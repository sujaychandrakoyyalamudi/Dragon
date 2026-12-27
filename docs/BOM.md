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
| Motors, propellers, flight electronics, sensors, receiver, two batteries (sections 3 and 4) | $377 | $626 |
| Frame parts: carbon plates, printed parts, tubes, screws (section 6) | $165 to $530 | $225 to $780 |
| **This drone without the shared items** | **$540 to $910** | **$850 to $1,410** |

| Shared by both drones (section 5) | |
|---|---:|
| Circuit boards for both drones (two link boards, sixteen sensor boards), assembled, with import charge | $530 |
| Cables and small parts for the boards | $35 |
| Remote ID module, moved between the drones | $89 |
| Stop switch: pocket handset with its two cells | $98 |
| Charger, 100 W USB-C adapter and cable | $85 |
| Fire-resistant battery bag, plug adapter | $15 |
| **Shared items** | **$852** |

**Both drones: about $2,250 to $3,170.** With one phone cradle moved between the drones instead of two:
about $2,170 to $2,980. The budget you named was $900 to $1,500.

Why it is over: the budget was set before the drones had to see obstacles all round and find their own way
back. That part costs about $725 (circuit boards $565 with cables, scanning LiDAR about $160). The stop switch
adds $140 and Remote ID, which the law requires, $89.

## 2. Options

| Option | You get | Cost | Notes |
|---|---|---:|---|
| **A. Dragon-S first** (my recommendation) | the small drone, complete, and every shared item | **$1,390 to $1,760**; with the first and third saving in section 7 about $1,310 to $1,670 | The better drone to learn on: ring guards, low speed, little more than half the weight of Dragon-L. Everything shared is then paid for and proven |
| ... then Dragon-L later | the large drone | $850 to $1,410 more; $770 to $1,220 if it shares the cradle | Order its motors, batteries and electronics before 9 February 2027 even if you build it later |
| **B. Both now** | both drones | $2,170 to $3,170 | One order of frame parts and one of circuit boards is the cheapest way to get both |
| **C. Dragon-L first** | the large drone and every shared item | $1,700 to $2,260 | Not what I would start with as someone new to drones: open 7-inch propellers and three times the speed |
| **D. Bench set first** | flight controller, satellite receiver, flow sensor, stop switch, and a bought radio board with two bought sensor boards | about $330 | No flying. You load the settings, pair the app, try the stop switch and see the sensors work before the circuit boards ($530) and the frames are ordered. All of it except about $65 goes into Dragon-S afterwards. Section 8 |

Option D combines with A or B: it only changes the order in which the money is spent.

**Chosen: option A, Dragon-S first.** Dragon-L is designed to the same level and follows later.

### What to order for Dragon-S, and when

| When | What | About |
|---|---|---:|
| 1. Now | Stop switch (handset, cells, RP1 receiver), flight controller, satellite receiver, flow sensor. Optional: the two bench-only items of section 8, to try the link firmware before the boards arrive | $265 to $330 |
| 2. Now, after someone who designs circuit boards has looked at the list in hardware/pcb/README.md, section 9 | The circuit boards. They take two to three weeks | $530 |
| 3. Now | Quotes for the frame parts from two or three services | free |
| 4. After the flight controller, the app and the stop switch work together on the desk | Motors, propellers, servo, both batteries, charger, battery bag, cables, Remote ID module, small parts | $425 |
| 5. After the quotes | Frame parts for Dragon-S with the one phone cradle, tubes, screws | $165 to $530 |

That is $1,390 to $1,760 in all. The Mac's charger and the plain board finish take about $85 off.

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
| Stop-switch receiver, RadioMaster RP1 V2 (ExpressLRS 2.4 GHz) | 1 | $18.99 | RadioMaster |
| microSD card for the flight log | 1 | $8 | [est] |
| Main battery: Auline 4S1P 3000 mAh Li-ion (18650 cells, 45 A, XT30) | 1 | $54.99 | GetFPV |
| Second battery: 4S 1800 mAh LiPo, 100C, about 205 g | 1 | $27 | [est]; for wind and for cold days |
| Battery lead with plug, capacitor 470 uF 35 V, two straps, four damper balls, bearing | 1 set | $15 | [est] |
| **Dragon-S without frame parts** | | **$377** | |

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
| Circuit boards, one order: 5 panels, 2 of them assembled | $530 | Range $430 to $650; about $400 without the import charge. It gives two link boards (no spare) and sixteen sensor boards (two spare). The order is the same size for one drone or two. Details and the order steps: [hardware/pcb/README.md](../hardware/pcb/README.md) |
| Sensor cables, LiDAR lead, headers | $35 | List in hardware/pcb/README.md, section 4 |
| Remote ID module, Dronetag BS | $89 | One module, moved between the drones. Its serial number goes into your FAA registration |
| Stop-switch handset, RadioMaster Pocket (ExpressLRS 2.4 GHz) with two 18650 cells | $98 | Handset $60 to $82. Any ExpressLRS 2.4 GHz handset with two switches does the job |
| Charger ISDT 608PD | $40 | $36.99 to $42.99 |
| 100 W USB-C adapter and 5 A cable | $45 | [est]. Not needed if your Mac's charger gives 60 W or more |
| Fire-resistant battery bag, XT60 to XT30 adapter | $15 | [est] |
| **Shared** | **$852** | |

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
| Circuit boards with the plain finish and without the two spare sensor boards | $40 | The spares |
| HGLRC satellite receiver on Dragon-L too | $20 | I found no test that shows the Matek to be better |
| LD19 LiDAR instead of the STL-27L | about $85 | A quarter of the points and less reach in sunlight: thin things are found late or not at all |
| No LiDAR on Dragon-L | $160 | Near obstacles Dragon-L then crawls (0.2 m/s in sun, 1.1 m/s in shade). Fine if you fly it only in the open |
| No second battery | $27 and $28 | Dragon-S: a lower wind rating and no flying below about 10 °C. Dragon-L: rated wind 11 m/s instead of 15 |

I would not save on: the stop switch, Remote ID, the battery bag, or the motors.

## 8. The bench set (option D)

| Part | Price | Used later |
|---|---:|---|
| MicoAir743v2-AIO-45A flight controller | $104.99 | Dragon-S |
| HGLRC M100-5883 and MicoAir MTF-02P | $42.48 | Dragon-S |
| RadioMaster Pocket with cells, RP1 V2 receiver | $117 | both drones |
| Seeed XIAO ESP32-S3 | $10 | [est]. Bench only |
| TCA9548A board and two VL53L7CX sensor boards with Qwiic sockets, cables | $55 | [est]. Bench only |
| **Bench set** | **about $330** | |

The link firmware has a build for the XIAO ([firmware/link/README.md](../firmware/link/README.md)). With this
set and no propellers you can load ArduPilot and the settings, pair the phone, see the app's checks before
take-off, try the stop switch, and watch two obstacle sensors work.

## 9. Tools

The list is in the [build guide](build-guide.md), section 2: about $120 to $190 if you own none of it.
