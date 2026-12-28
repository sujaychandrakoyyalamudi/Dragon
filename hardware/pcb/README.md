# Dragon circuit boards

Two small boards for the camera drones, designed in KiCad:

- **Dragon Link** (42 x 44 mm): the radio module that talks to the iPhone, clean 5 V for the camera-tilt servo and the scanning LiDAR, and eight sockets for distance sensors.
- **ToF pod** (13 x 11 mm): one ST VL53L7CX distance sensor with a cable socket. A drone with the ring option carries seven.

**The pods are an option since 27 December 2026.** Their sensor reaches 0.2 to 0.5 m in daylight and 0.8 to 2 m in the dark (maker's data sheet DS13865 Rev 8, page 22), not the 2.5 to 3.5 m this project first assumed. Outdoors by day the scanning LiDAR does the work, and I would order the first boards **without the pods' parts**: step 1 below says how. The Dragon Link is needed in every case.

**Status: version 1.0, never built.** Everything here was checked by computer only. Section 8 says what that proves and what it does not. Please have a qualified person go through section 9 before you spend money.

| <img src="dragon-link/renders/dragon-link-top.png" width="330"> | <img src="tof-pod/renders/tof-pod-top.png" width="330"> |
|---|---|
| Dragon Link from above | ToF pod from above |

## 1. What is in the folders

| Folder | Content |
|---|---|
| `drone-set-panel/` | **What you order:** one Dragon Link and eight pods in one 72 x 96 mm panel |
| `dragon-link/` | KiCad project of the Dragon Link (`dragon-link.kicad_pro`), schematic as PDF (6 pages), assembly drawing |
| `tof-pod/` | KiCad project of the pod, schematic as PDF, assembly drawing, and a panel with eight pods only |
| `*/fab/` | Files for the board maker, numbered in the order you upload them: `1-gerbers…zip`, `2-bom…csv` (parts), `3-placement…csv` (where each part sits). `parts-list-full.csv` adds the job of every part and its substitutes |
| `*/checks/` | Reports of all checks |
| `*/renders/` | Pictures |
| `lib/` | Symbols, footprints and simple 3D models used by both boards |

The projects open in KiCad 7 or newer. The panels were made from the two boards with KiKit 1.6.0. If you change a board, its panels and all files in `fab/` have to be made again.

## 2. How to order and first power-up

The steps use the order page of JLCPCB. That page could not be opened while this was written: the option names come from memory and from help pages found by web search (27 December 2026), so the wording may differ.

### Order

1. **Decide the quantity.** Order **5 bare panels, 2 of them assembled**. Two assembled panels give 2 Dragon Links and 16 pods. With the ring you need 2 and 14, so there are two spare pods but **no spare Dragon Link**. The three bare panels left over are only good for soldering practice.
   **Without the ring (recommended for the first order):** before you upload files 2 and 3, delete every line whose part name starts with P, as under "Other ways to order". The pods' boards then arrive bare, and the order costs about $315 instead of $530 [est]. Pods can follow later as an order of their own.
2. **Upload the board file** `drone-set-panel/fab/1-gerbers-drone-set-panel.zip`. The page should find 4 layers and 72 x 96 mm.
3. **Tick these board options:**

   | Option | Choose |
   |---|---|
   | Material, layers, quantity | FR-4, 4 layers, 5 pieces |
   | Different designs | 2 |
   | Delivery format | Panel by customer (nine boards in one panel, already drawn) |
   | Thickness | **1.0 mm**, not the usual 1.6 mm |
   | Surface finish | ENIG (gold, flat). If it is not offered with 1.0 mm: lead-free HASL. Do not change the thickness |
   | Copper | 1 oz outside, 0.5 oz inside |
   | Vias | tented (covered with solder mask) |
   | Impedance control, gold fingers, castellated holes | no |
   | Confirm production file | yes |
   | Colour | any; green is usually cheapest |

4. **Switch on assembly:** type **Standard** (the radio module is not accepted for "Economic"), **top side**, 2 pieces, tooling holes "added by customer", **"confirm parts placement" yes**. Leave the boards in the panel.
5. **Upload the parts list** `2-bom-drone-set-panel.csv` and **the placement file** `3-placement-drone-set-panel.csv` from the same folder.
6. **Check the parts page line by line.** Every supplier number (LCSC) in the list is **unverified: confirm it when ordering**. The maker's part number must match the column "Manufacturer Part". If a part is out of stock, take a substitute from `dragon-link/fab/parts-list-full.csv` or `tof-pod/fab/parts-list-full.csv`.
7. **Check the preview picture before you pay.** This matters most: the angles in the placement file were converted with a published table that does not cover every part. Compare with the two assembly drawings (red dot = pin 1, red K = the striped end of a diode, red + = plus) and with `drone-set-panel/renders/drone-set-panel-top.png`:
   - radio module U5: the antenna end lies over the notch in the panel, away from the board;
   - distance sensors PU1-1 to PU1-8: pin-1 dot as in the pod drawing. The two rows of pods are turned 180 degrees to each other, so the sensors are too;
   - diodes D1 to D5 and the light D6;
   - capacitors C11 and C25: the stripe is **plus**;
   - chips U1, U2, U7: pin-1 dot;
   - sockets and USB-C: openings point outwards.

   If something is turned, correct it in the preview or write a remark, and answer the questions their engineers send.
8. **Leave these for yourself.** They are not in the files for the board maker: J1 (battery wires), J2 (servo header), J3 (servo signal wires), J6 (LiDAR socket).

### When the boards arrive

9. **Look first**, with a magnifier: parts missing, turned or standing up; solder bridges between the legs of U1, U2, U7 and the USB-C socket.
10. **Break the boards out** at the rows of small holes, slowly, by bending the frame and not the part side. File the edges flat, away from your face and with the dust kept off the sensors. Then pull the protective film off each sensor.
11. **Solder by hand:** battery wires to J1 (22 AWG silicone wire, red to **+**, black to **-**, at least 10 cm), header J2, wires to J3, socket J6. Solder J2 only after breaking the board out, because the header sticks out over the frame.
12. **Measure with a multimeter, nothing connected.** From GND to each of the pads VBAT, 5V, 3V3 and S3V3 on the underside: none may read below 100 Ohm.

### First power-up

> **Rule for the bare board.** First power always comes from a bench supply. On a 6S battery, connect the board only **together with the ESC on the same leads** (the ESC's big 470 uF capacitor swallows the spike), **or with a 100 uF 50 V electrolytic capacitor across its battery pads** (stripe to minus). Without either, plugging in makes a spike of about 40 V, 44 V in the worst case, at a chip that is built for 40 V.

13. **Bench supply at 12 V, current limit 0.2 A.** No servo, no sensors, no LiDAR. Connect plus to +, switch on. After a short jump the current should fall well below 0.1 A. If it stays at the limit, switch off and look for a solder bridge.
14. **Measure on the underside,** black probe on GND: 5V reads 4.9 to 5.2 V, 3V3 reads 3.2 to 3.45 V, S3V3 reads 0 V (the firmware switches it on later). If one is wrong, stop.
15. **Raise the supply slowly to 16.8 V, then 25.2 V.** The 5 V must not move and nothing may get too hot to touch within a minute.
16. **Load the firmware** over USB-C from `firmware/link/esp` (`idf.py -p <port> flash`; the board does not need the bench supply for this). If the computer does not see the board: hold PAIR, tap RESET, release PAIR.
17. **Let the firmware check the board:** open its USB console and type `status`. Set the drone with `layout s` or `layout l`. **Without the ring of pods (the first order): type `ring off`.** Then `save`. A new board expects the ring and reports every pod it does not find; with `ring off` it waits for none. With the ring: as long as pods are missing, the light changes between red blinks (their number is the fault code) and slow blue blinks: that is normal at this point. With all seven pods working only the slow blue blinking remains. Fault 11 means that the scanner is silent, which is normal on USB power. The codes are in `docs/dragon-link.md` section 6.
18. **Add one thing at a time** with the limit at 1 A: with the ring, first a pod on port 0 (`ranging show 0` draws its picture), then the other pods; then the servo without the camera on it.
19. **Scanning LiDAR:** do the cable test in section 4 first, with the power off. Then raise the limit to 1.5 A, plug it in and type `lidar`.
20. **On the drone:** solder the board's battery wires to the ESC's battery pads, where its big capacitor sits. For the first battery use a smoke stopper (a current-limiting plug), propellers off.

### Other ways to order

- **Pods only:** `tof-pod/fab/panel-of-8/` (2 layers, 72 x 70 mm, 1.0 mm, eight pods per panel, otherwise as above).
- **Dragon Link only, for a spare:** the same one-drone panel, but delete all part names starting with P from files 2 and 3. The board cannot be ordered assembled on its own: the assembler asks for at least 70 x 70 mm.
- **Cheapest start:** a Seeed XIAO ESP32-S3 with bought sensor boards runs the same firmware. Wiring in `docs/dragon-link.md`.

## 3. What it costs

**Every price is an estimate** in US dollars. "Web" means undated pages found by web search on 27 December 2026, "library" a copy of the assembler's parts data from September 2026.

| One order for both drones | Estimate | Basis |
|---|---|---|
| 5 bare panels, 4 layers, 1.0 mm, ENIG | $40 | memory; two designs in one panel cost extra, amount unknown |
| Assembly set-up, Standard, one side | $26 | web, help page |
| Stencil | $9 | web, help page |
| Loading 48 part types (19 x $3.07, 29 x $1.53) | $103 | web, help page |
| Soldering, about 1,360 joints | $2 | web, help page |
| Placement check, X-ray, packing | $5 | guess |
| Parts for 2 Dragon Links, $13.12 each | $26 | see below |
| Parts for 16 pods, $10.19 each | $163 | see below |
| **Boards and assembly** | **$374** | |
| Shipping | $25 | guess |
| Import charge, delivery to the US (35 % in advance) | $131 | web, help page of March 2026; other countries differ |
| **Total** | **about $530** | realistic range $430 to $650; about $400 without the import charge |

| Parts of one Dragon Link | Estimate | Seen |
|---|---|---|
| ESP32-S3-MINI-1-N8 | $4.70 | $3.92 to $4.92 |
| AP64501SP-13 (5 V converter) | $1.50 | $1.22 to $1.73; stock figures from 0 to 10,870 |
| 9 sensor sockets | $1.35 | $0.13 to $0.17 each |
| 2 polymer capacitors 100 uF | $1.12 | $0.48 to $0.64 each, often out of stock |
| TCA9548A | $0.90 | $0.70 to $1.08 |
| TPS2557 and 2 x TPS2553 | $1.10 | $0.52 to $0.64 and $0.18 to $0.30 |
| All other parts | $2.45 | library and memory |

One pod: VL53L7CX $10.00 (seen $8.18 to $14.23), socket $0.15, the rest $0.04.

**Where the price swings:** the **VL53L7CX** decides. At $14.23 instead of $10 the order costs about $90 more, at $8.18 about $40 less. The radio module and the 5 V converter move the total by only a few dollars, but the converter's stock is uncertain (substitute: AP64351SP-13). **To save:** leave out the two spare sensors (delete PU1-8 from files 2 and 3; about $27), take HASL instead of ENIG (about $15, a guess), use the assembler's new-customer coupons.

## 4. Cables and small parts to buy

| What | How many (both drones) | Search for |
|---|---|---|
| Pod cables, Dragon-S | 1 of 200 mm (port 0), 3 of 300 mm (ports 3, 5, 6), 3 of 400 mm (ports 1, 2, 4) | "STEMMA QT / Qwiic JST SH 4-pin cable" in that length. Part numbers were not confirmed: go by the length in the listing |
| Pod cables, Dragon-L | 3 of 200 mm (ports 0, 1, 5), 4 of 300 mm (ports 2, 3, 4, 6) | as above |
| Spare cables | 1 of each length | as above |
| Flight-controller leads | 2 | one 200 mm Qwiic cable cut in half |
| LiDAR lead | 1 per LiDAR | "JST ZH 1.5 mm 4-pin cable, plug on both ends, pin 1 to pin 1", 150 to 200 mm |
| Phone lead (optional) | 1 | short USB-C to USB-C **data** cable; in flight the phone uses Bluetooth |
| Servo header J2 | 2 | 3-pin 2.54 mm right-angle pin header |
| LiDAR socket J6 | 2 | JST B4B-ZR(LF)(SN) |
| Wire, screws | | 22 AWG silicone wire; M1.6 screws for the pods, M2 for the board |

Allow about $30 to $40. The pod cables are needed only for a drone that gets the ring of seven sensors. Their lengths
follow the routes in the CAD ([hardware/cad/README.md](../cad/README.md), section 2(d)): on Dragon-S about 169, 299,
373, 260, 355, 276 and 260 mm for ports 0 to 6, with 25 mm of slack, and on Dragon-L 141, 190, 278, 263, 261, 196
and 280 mm. A 400 mm cable is long for this kind of bus: if a sensor drops out, lower the bus speed in the link
board's firmware first (`BUS_HZ` in `firmware/link/esp/main/sensors.c`).

**Three warnings:**

1. **Pod cables** must join pin 1 to pin 1. Some JST-SH cables have one end reversed. On a Qwiic cable the colours are black GND, red 3.3 V, blue SDA, yellow SCL. Pods are for 3.3 V only: never plug one into a 5 V port.
2. **Flight-controller lead:** the names at socket FC are seen from this board, so TX goes to RX of the flight controller and RX to its TX. Pin 1 of the socket is empty.
3. **LiDAR lead: test before use.** The socket has the order printed in the manuals of the LD19 and of the STL-27L (data sheet V0.3): 1 TX, 2 PWM, 3 GND, 4 5V. The order is therefore confirmed on paper, but a cable can still be made the other way round. With the power off, plug the cable into the board and use the beeper of the multimeter at its loose end: the contact that will meet the LiDAR's **P5V** pin must beep to the hole marked 5V, the one for **GND** to the hole marked GND. All four names are printed in full on the **underside**; go by those. The small "TX" and "5V" on the top are partly eaten by drill holes.

   **If the cable is reversed,** 5 V lands on the LiDAR's data output and its ground runs only through resistors. The current limit (about 1.2 A) protects this board, and two 470 Ohm resistors protect the radio chip, but **neither protects the LiDAR: it can be destroyed**. If only 5 V and GND are swapped, it gets reversed supply voltage, with the same result.

## 5. Connections

| Connector | Order | Notes |
|---|---|---|
| J1 battery | + and - pads | **10 to 26 V (4S to 6S), 28 V at most** |
| J2 servo | GND, 5V, signal | about 2.2 A limit |
| J3 servo signal in | signal, GND | from the flight controller's PWM output, straight through to J2 |
| J4 "FC" | empty, TX, RX, GND | 460800 baud, 470 Ohm in both lines |
| J5 USB-C | | firmware, console, power for the radio and sensors on the bench. **USB cannot power the servo or the LiDAR** and cannot reach the battery |
| J6 LiDAR | TX, PWM, GND, 5V | about 1.2 A limit, off until the firmware switches it on |
| Ports 0 to 7 | GND, 3V3, SDA, SCL | 3.3 V, about 1.2 A limit for all eight together |

Buttons: PAIR (hold 2 s to pair a new phone) and RESET. **PAIR held during power-up or RESET starts the USB loader instead of the firmware.**

### Pins of the radio module

All 16 functions agree with `docs/dragon-link.md`, with `firmware/link/esp/main/board.h` and with link protocol version 2.

| Pin | Function | Fitted on the board |
|---|---|---|
| GPIO17 / 18 | flight controller TX / RX | 470 Ohm each |
| GPIO8 / 9 | I2C SDA / SCL to the switch U7 (address 0x70) | 2.2 k pull-ups |
| GPIO10 | switch reset, low = reset | 10 k pull-up |
| GPIO11 | servo overload, low = overload | 10 k pull-up |
| GPIO12 | sensor supply on | 100 k pull-down: off at start |
| GPIO13 | sensor overload, low = overload | 10 k pull-up |
| GPIO14 | LiDAR supply on | 100 k pull-down: off at start |
| GPIO15 / 16 | LiDAR data in / motor speed out | 470 Ohm each; GPIO16 has 10 k pull-down |
| GPIO5 / 6 / 7 | light red / green / blue, low = on | |
| GPIO0 | PAIR button | 10 k pull-up |
| GPIO19 / 20 | USB D- / D+ | surge protection U6 |
| GPIO43 / 44 | start-up messages, pads TX0 / RX0 | 3.3 V, 115200 baud |
| GPIO3, 45, 46 | left open | the chip's own defaults: normal start from flash |

**This agrees with `docs/dragon-link.md`.** The input stands 28 V at most (reason in section 7). The LiDAR's switch has no overload signal: an overload shows only as "LiDAR silent" (11 red blinks).

## 6. Size and mounting

Positions are in mm from the board centre, seen from above with the antenna at the top; x to the right, **y down**.

**Dragon Link**

| Item | Value |
|---|---|
| Board | 42 x 44 mm, 1.0 mm thick, corners 1.25 mm |
| Holes | four, 2.2 mm (M2), at (±12.75, ±12.75); screw heads and standoffs up to 4.2 mm wide |
| Antenna | sticks out 5.1 mm over the top edge, x -7.7 to +7.7. Keep metal and carbon 15 mm away from it (the maker's advice, from memory) |
| Right edge | ports 0, 1, 2, 3 at y -17.7, -10.6, -3.5, +3.6; servo header at y +15.4 (GND), +17.9 (5 V), +20.4 (signal), sticks out about 8.6 mm |
| Left edge | ports 7, 6, 5, 4 at y -17.7, -10.6, -3.5, +3.6; FC socket at y +17.7 |
| Bottom edge | battery wires at x -12.7 (-) and -8.2 (+); USB-C at x +4.9, sticks out 1 mm; servo signal at x +11.5 (signal) and +14.0 (GND) |
| LiDAR socket | centre (+10.5, +8.6), body 7.5 x 3.5 mm, cable plugs in from above |
| Space for cables | 10 mm beside each side socket, 10 mm above the LiDAR socket |
| Height | tallest part 5.6 mm (LiDAR socket; sources say 4.5 to 5.6), everything else about 3.3 mm or less; underside 1.5 mm for solder pins |
| Mass | **9 to 11 g** without cables (estimate) |

**Pod,** held upright, which means the **UP arrow and the cable socket point up**

| Item | Value |
|---|---|
| Board | 13 x 11 mm, 1.0 mm thick, corners 1.0 mm |
| Holes | two, 1.8 mm (M1.6), 5.2 mm left and right of the centre and 3.9 mm above it; heads up to 3 mm wide |
| Sensor | 2.55 mm below the centre, 1.6 mm tall, looks straight out of the board. Its 60 x 60 degree view is clear of the socket; the airframe must keep clear a pyramid of 74 x 74 degrees |
| Height | about 3 mm (socket); leave 10 mm above the board for plug and cable |
| Edges | up to 0.2 mm larger at the break-off points until filed |
| Mass | about 0.6 g (estimate) |

## 7. How it works, and the numbers

**Battery input.** Fuse F1 (3 A), then Q1, which blocks swapped battery leads, then the spike clamp D2, then the 5 V converter U1.

**The 5 V path.** The servo switch U2 and the LiDAR switch U8 take the 5 V **straight from the converter's output**, so the servo loses no diode voltage. Only the 3.3 V converter U3 sits behind the two diodes that choose between battery and USB (D4, D5). Servo and LiDAR have separate switches: a stalled servo does not take the LiDAR down, or the other way round.

**5 V converter (U1 AP64501SP-13: 3.8 to 40 V, 5 A, 570 kHz)**

| Quantity | Result |
|---|---|
| Output voltage | 0.8 V x (1 + 27k / 5.1k) = 5.04 V |
| Starts / stops | **starts at about 7.6 V rising (8.2 V at worst), stops at about 6.6 V falling** (R2 100k, R3 18k, with the enable pin's own currents). A 4S pack held at 10.8 V under load stays far above that |
| Coil L1 3.3 uH, 6 A saturation, 38 mOhm | ripple 5.04 x (1 - 5.04/26) / (3.3 uH x 570 kHz) = 2.2 A; peak at 3 A load 4.1 A |
| Output capacitors | 3 x 22 uF 25 V, about 40 uF left at 5 V; ripple about 12 mV |
| Input capacitors | 2 x 10 uF 50 V and 100 nF, about 6 uF left at 25 V |
| Soft start | 22 nF, about 4 ms |
| Loop compensation | 15 k and 3.3 nF (the maker's table for 5 V: 15.8 k and 2.7 nF) |
| Loss at 24 V in | 1 A: 0.39 W (93 %), 2 A: 0.77 W (93 %), 3 A: 1.3 W (92 %) |

**3.3 V converter (U3 TLV62569, 2 A, 1.5 MHz):** 0.6 V x (1 + 100k / 22k) = 3.33 V. Coil 2.2 uH. Load 0.6 to 0.75 A in normal use, 1.7 A at worst.

**Current limits** (lowest / typical / highest): servo 1.90 / 2.17 / 2.39 A; sensors and LiDAR 1.09 / 1.17 / 1.26 A each. Eight sensors at their maximum need 1.04 A. The LiDAR needs 0.54 A to start and 0.29 A to run.

**5 V budget** (converter rated for 3 A; the chip itself for 5 A)

| Situation | Servo + LiDAR + radio and sensors |
|---|---|
| LiDAR starts while the servo moves (1 A assumed) | 1.0 + 0.54 + 0.56 = 2.1 A |
| Servo stalled, LiDAR running | 2.17 + 0.29 + 0.56 = 3.0 A |
| Everything at its maximum | 2.39 + 0.54 + 1.27 = 4.2 A: above the rating, for a short time only; the coil peaks at 5.3 A, below its 6 A |

The firmware helps: it starts the LiDAR 2 s after power-up and never while the servo is overloaded.

**Which spikes the board stands** (simulated, `dragon-link/checks/input-spikes.txt`)

| Case | Voltage at the converter (works to 40 V; damage above 42 V steady or 45 V for 0.4 s) |
|---|---|
| Plugged in on the drone, together with the ESC and its capacitor, 6S | 24.5 V |
| All four motors brake at once on a full 6S pack: 60 A pushed back for 50 ms (120 A pulses at 24 kHz, 94 J; pack 90 mOhm, wiring 10 mOhm, ESC capacitor 470 uF with 25 mOhm) | 31.2 V average, 33.2 V peak |
| Bare board plugged into 4S | 24.7 V, 27.1 V at worst |
| Bare board plugged into 6S | **40.3 V, 44.3 V at worst**, for under 3 microseconds |
| The same with 100 uF 50 V across the battery pads | 27.6 V, 28.3 V at worst |
| Other surges of about 1 ms | below 40 V for up to 6.8 A, below 42 V for up to 9.2 A |

D2 is an SMBJ28A. A 33 V type could not promise to stay below 40 V. A 26 V type would take about 60 W during hard braking and has only 0.8 V of room above a full 6S pack. The price: a **steady** voltage above 28 V is not allowed. From 31 to 34 V D2 conducts, overheats, and the fuse blows. Not covered: the battery coming loose while the motors brake, which would endanger the ESC as well.

**Temperature** (heat calculation in the real copper, plus or minus 30 %), rise above the air around the board:

| | Still air: board / converter chip | Moving air: board / converter chip |
|---|---|---|
| Flight with LiDAR and seven sensors, 1.5 W | +40 / +45 °C | +16 / +21 °C |
| Servo stalled all the time, everything on, 2.5 W | +68 / +81 °C | +27 / +41 °C |

The chip may reach 125 °C, the air around the radio module 85 °C. Do not seal the board into foam, and do not leave a servo stalled.

**Copper.** All power paths were solved for the highest current the parts allow. They are 1.2 times or more as wide as the IPC-2221 formula asks (20 °C rise), except two spots a few millimetres long on an inner layer, at (15.3, 5.6) and (18.9, 17.2), with 0.5 and 0.4 times. They carry that current only while the servo is stalled, and the voltage drop shows that they cannot heat themselves by more than 3 °C. Vias on the power nets: 5 V 11, servo output 5, 3.3 V 12, sensor supply 15, ground 44; the busiest carries 0.8 A (1.2 A with a shorted sensor cable). Details in `dragon-link/checks/copper-current-check.txt`.

## 8. What was checked, and what only a built board can show

**Checked by computer** (reports in the `checks/` folders)

| Check | Result |
|---|---|
| Electrical rules, KiCad 9.0.8, all severities | both boards: 0 errors, 0 warnings, so nothing had to be explained away |
| Schematic against a separate, hand-written connection table | Dragon Link: 70 nets and 329 pins agree. Pod: 8 nets and 40 pins agree |
| Board against schematic | every net has the same pins on the board; 0 unconnected; no missing or extra parts |
| Design rules, KiCad 7.0.11 **and** 9.0.8 | both boards and both panels: 0 violations, 0 unconnected |
| Rules used | track and space 0.15 mm (battery 0.25), via 0.3 mm hole in 0.6 mm pad, hole to copper 0.25 mm, copper to edge 0.3 mm |
| Do the checks notice faults? | yes: a copy broken on purpose gave 28 violations and 3 unconnected items |
| Fabrication files read back with another program (gerbonara) | outline and all drill holes agree with the board files, four of four sets |
| One-drone panel against the single boards | pads, tracks and copper of all nine boards identical |
| Input spikes, copper current, temperature | calculated, see section 7 |

Three notes on the reports. KiCad 7 prints an internal message ("Invalid polygon detected") during one test on the Dragon Link; KiCad 9 runs the same test without it and also finds nothing. Three KiCad tests for part outlines and mounting holes were off, as KiCad ships them. In the panel projects the notice about holes that belong to no library is off as well.

**Only a built board can show**

- that it starts, and that both converters stay stable and quiet under load;
- the real temperatures, spikes and inrush current. The behaviour of the input capacitors, the pack and the ESC in the simulation is assumed;
- radio range with the antenna next to the airframe;
- whether the assembler's machine placed every part the right way round, and the solder joints under the sensors and the radio module;
- whether the distance sensors work over the real cable lengths and see past the airframe;
- whether the LiDAR's cable, pin order and connector height fit;
- the real mass.

### Self-review

| Topic | Finding |
|---|---|
| Start-up order | 5 V, then 3.3 V, then the radio (10 ms delay). Sensors and LiDAR stay off until the firmware switches them on. The servo gets 5 V at once |
| Unwanted return paths | USB cannot reach servo, LiDAR or battery (D4); the battery cannot reach USB (D5). The firmware must keep the switch U7 in reset while the sensor supply is off, and GPIO16 low while the LiDAR is off; it does |
| Limits at 6S | inside the parts' limits on the drone, in the simulation; bare board only with the rule in section 2 |
| Start-up pins | GPIO0 has a pull-up and the button; GPIO3, 45 and 46 are open |
| USB | two 5.1 k resistors on CC, surge protection, both plug directions connected |
| I2C | 3.3 V everywhere; every pod has its own channel and pull-ups |
| Antenna | over the board edge, no copper under it; the nearest converter coil is about 17 mm away |
| Heat | fine with some air movement; see section 7 |
| Connectors and labels | every connector is labelled. Weak: "5V" and "TX" beside the LiDAR socket on the top lose 36 % and 12 % of their ink to drill holes |
| Test access | pads for VBAT, 5V, 3V3, S3V3, GND (2), TX0 and RX0 underneath |

## 9. For a qualified person

**Before ordering**

1. Q1 (SI2319CDS): the current when the battery is plugged in reaches 57 A for microseconds on the drone, 132 A for the bare board. Its pulse rating, probably 20 A for longer pulses, was not confirmed.
2. The pod's solder pads against ST's current drawing for the **VL53L7CX**. That drawing could not be opened; the pads follow ST's drawing for the VL53L5CX, which ST calls pin-compatible.
3. Stability of the 5 V converter with the polymer capacitors behind the switches.
4. The two narrow inner-layer spots named under "Copper" in section 7.
5. Clamp D2 and fuse F1 together: is a 3 A, 125 V fuse suitable for the fault current of a 6S pack?
6. The light D6: that its pin 4 is the common plus was concluded, not read.
7. All angles in the placement file.

**Before the first battery**

8. The polarity of the soldered battery wires, and no strands reaching the neighbouring parts.
9. The results of steps 12 to 18.
10. That the ESC really has its 470 uF capacitor, and that the board's wires sit next to it.
11. If possible, an oscilloscope on the VBAT pad while the motors brake, propellers off: it should stay below 34 V.

## 10. Where the facts come from

"Opened" means the document itself was read. "Extract" means the text of the document as shown by a web search. Maker and distributor sites could not be opened from here.

| Fact | Source | How sure |
|---|---|---|
| Sensor solder pads and orientation | ST DS13754 Rev 2 (VL53L5CX), opened; the same pads in SparkFun's production file for its VL53L5CX board | good for the L5CX; **not confirmed for the L7CX** |
| Sensor pins, capacitors, resistors | ST DS13865 Rev 4 (VL53L7CX), extract. The handling of the pins RSVD5, RSVD6 and I2C_RST only from the L5CX sheet | fairly good |
| LiDAR plug (ZH 1.5 mm, order TX, PWM, GND, P5V; data at most 3.5 V) | LD19 Development Manual V2.5 page 4 and LD19 Datasheet V1.0, opened (github.com/LudovaTech/lidar-ld19-tutorial, github.com/Myzhar/ldrobot-lidar-ros2) | good for the LD19; the STL-27L data sheet V0.3 (DFRobot SEN0589) gives the same order |
| STL-27L 0.29 A running, 0.54 A starting | data sheet as read by the firmware work | second-hand |
| LiDAR socket 5.6 mm tall | distributor pages say 4.5, 5.5 and 5.6 mm | conflicting |
| U1 limits 42 V and 45 V for 0.4 s; enable 1.18 V and 1.09 V with 1.5 and 5.5 uA | Diodes DS41980, extract. The start and stop voltages were calculated from these | fairly good |
| Values around U1 | Diodes evaluation board manual, extract | fairly good |
| Current limits of U2, U4, U8; values around U3 | TI data sheets TPS2557, TPS2553, TLV62569, extracts | fairly good |
| D2: 28 V, conducts from 31.1 to 34.4 V, 45.4 V at 13.3 A | distributor listings of the Littelfuse part | fairly good |
| Radio module pins and pads | Espressif's KiCad library, opened | good |
| Other footprints | KiCad's official libraries, opened | good |
| Loss of capacitance with voltage; cooling by air; ESC and pack data in the simulation | assumptions, textbook values | rough |
| Order-page options, bare-board price | memory and extracts of help pages | check when ordering |

**Placement angles.** KiCad and the assembler count part angles differently. The offsets come from the table in the KiBot project: 180 degrees for the SOT-23 family, C11, C25 and the USB-C socket, 270 for U1, U2 and U7. The sockets use 180 by analogy with related JST types. For U5, D6, the sensors and the buttons no information was found, so they are as drawn. That is why the preview check in step 7 matters.

## 11. Licences of the library parts

Symbols and footprints from the KiCad libraries and from Espressif's KiCad library: CC-BY-SA 4.0 with the exception that allows free use in designs. Button footprint: from CDFER's JLCPCB-Kicad-Library, MIT. Holes and marks in the panel frames: KiKit, MIT.
