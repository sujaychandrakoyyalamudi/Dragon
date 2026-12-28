# Avionics, reusable software and prior art for Dragon-S and Dragon-L

As of 2026-12-26. Companion to [us-regulations.md](us-regulations.md), which covers Remote ID, FCC rules and import duty.

## Summary

| Item | Dragon-S (3.5-inch, 500–600 g) | Dragon-L (7-inch, 1.2–1.5 kg) |
|---|---|---|
| Flight controller and ESC | **MicoAir743v2-AIO-45A**, 10 g, $105 | **MicoAir743v2 + MicoAir 55A AM32 stack**, 24 g, $123 |
| Backup | GEPRC TAKER H743 Mini + TAKER H60 Mini ESC, 23 g | TBS Lucid H7 + TBS Lucid 6S 60A ESC, 21 g, about $110 |
| GPS and compass | HGLRC M100-5883, 7.7 g, $20 | Matek SAM-M10Q-5883, 7.5 g, $41. Upgrade: ARK DAN GPS, 25 g, $145 |
| Optical flow + height | MicoAir MTF-02P, 1.5 g, $22 | MicoAir MTF-01P, 8 g, $42 |
| RC receiver | RadioMaster RP1 V2, 2.2 g | RadioMaster RP3 V2 (two antennas), 4.6 g |
| Phone link | Bluetooth LE to an ESP32-S3; USB-C Ethernet on the same chip as fallback | Same. Test the board's own Bluetooth LE first |
| Cradle servos | 1 × KST X08H Plus | 2 × KST X08H Plus |
| **Avionics total** (no motors, frame, props, battery or phone) | **58 g, $344** | **96 g, $448** |

Both boards run the same ArduPilot firmware target (`MicoAir743v2`) [M], so one parameter base and one phone app serve both drones.

**Findings that change the design**

1. **Many popular small flight controllers will not work.** ArduPilot's standard builds for 1 MB boards leave out the camera mount that drives the cradle, and most also drop optical flow [P]. Buy only 2 MB (STM32H743) boards. This rules out the popular F405 and F745 all-in-ones.
2. **The iPhone can already talk to Dragon-L's board with no added hardware**, over the board's own Bluetooth LE [P]. But anyone nearby can connect to it without pairing [P], so it needs MAVLink signing before it is used in public (§3.6).
3. **ARKit and good video cannot run together.** ARKit holds the camera [S]. Track with AVFoundation + Vision, and leave position hold to GPS and optical flow. I found no documented flight that fed iPhone ARKit position into ArduPilot or PX4.
4. **Servo steps are visible at 4K.** The finest step ArduPilot can command is about 5 pixels at the main lens, and a good servo's deadband is about 9 [C]. Use servos for slow framing and let the iPhone's own stabilisation remove fast motion.
5. **The heaviest iPhone is now 249 g** (18 Pro Max) [M], above the brief's 233 g limit. Size the cradle and thrust for 250 g, or confirm which phone it is.

**Settle these before buying or flying**

| Question | Why it matters | How to settle it |
|---|---|---|
| Which iPhone? | 165 to 249 g; sets cradle, balance and thrust | Ask the owner |
| Does the Dragon-S board have Bluetooth? | MicoAir's product page says yes, on UART8; its manual does not mention it [U] | Look for `MicoAir743v2-…` in a Bluetooth scanner app when it arrives |
| Dragon-S board angle | The manual says it mounts at 45° [M]. The shared firmware applies no 45° correction [P], and I could not confirm whether one is needed [U]. A wrong setting would flip the drone at takeoff | Tilt by hand and check the horizon, props off. If it is wrong, set `AHRS_ORIENTATION` (1 or 7 are the 45° options) |
| Motor order, both drones | The board's intended default never takes effect, because of a naming slip in ArduPilot's board file [P] (§9.2) | Set `FRAME_TYPE` explicitly and run the motor test, props off |
| Laser height sensors | MTF-01P/02P use laser time-of-flight. A pending FCC proposal covers some LiDAR drone gear ([regulations §7.3](us-regulations.md)) | Buy early. Using one you own is not restricted |
| Compass and phone magnets | The phone's MagSafe ring may disturb the compass (§2.2) | Measure with the phone mounted, at several tilt angles |
| Prices and stock | All from cached listings. A 25% duty on drone parts starts 9 February 2027 | Check at checkout; order before then |

---

## How this was checked

| Tag | Meaning |
|---|---|
| **[P]** | Primary source I opened: ArduPilot source and docs, board definition files, project repositories, GitHub issues |
| **[M]** | Manufacturer's or Apple's own page, read only as a search-engine extract |
| **[S]** | Secondary: retailer, press, forum or community report, mostly search extracts |
| **[C]** | Calculated here |
| **[I]** | My inference or engineering estimate |
| **[U]** | Unverified or conflicting |

The regulations report uses [P] for what I call [M].

**Not reachable from this session:** `micoair.com`, `store.micoair.com`, `pyrodrone.com` and `discuss.ardupilot.org` did not resolve in the fetch tool, and `firmware.ardupilot.org` was refused by the network policy. So I did not see vendor pages in full, or confirm that a stable 4.7.3 build is listed for each board. Adding those hosts to the environment's allowed hosts would let a later session check.

**Versions read:** ArduPilot master, 24 December 2026 (4.8.0-dev). Current stable Copter is **4.7.3** (14 November 2026); 4.7.4-beta1 followed on 30 November [P] ([release notes](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/ReleaseNotes.txt)). Details from master may differ slightly in 4.7.3.

---

## 1. Flight controllers and ESCs

### 1.1 Flash size decides

| Feature | Standard 1 MB build (F405, F745) | 2 MB build (H743) |
|---|---|---|
| Camera mount (cradle servos, gimbal messages) | **Removed** | Included |
| Optical flow | **Removed** on FPV-type boards | Included |
| Height sensors using the MSP protocol, such as the MicoAir modules | **Removed** on FPV-type boards | Included |
| Position from a camera (`ODOMETRY`) | **Removed** | Included |
| GUIDED flight mode | Kept | Included |

Sources: `minimize_common.inc`, `minimize_fpv_osd.inc` and feature headers [P] ([hwdef folder](https://github.com/ArduPilot/ardupilot/tree/master/libraries/AP_HAL_ChibiOS/hwdef)). ArduPilot's [custom build server](https://ardupilot.org/copter/docs/common-custom-firmware.html) might restore some features if they fit, but that adds a step to every update.

**Ruled out for this reason:** SpeedyBee F405 AIO, iFlight BLITZ F745 AIO, Flywoo F745, JHEMCU F405 Pro, BETAFPV F405, ACNS F405 AIO, MicoAir405 Mini.

### 1.2 Flight controllers that fit

All use the STM32H743 with 2 MB flash. "Spare serial ports" means after GPS, RC, phone link and optical flow are connected. Remote ID needs power only.

| Board (ArduPilot target) | IMUs; barometer | Spare serial ports | Outputs beyond 4 motors | Regulators | Wireless | Mass, mounting | Price |
|---|---|---|---|---|---|---|---|
| **MicoAir743v2-AIO-45A** (`MicoAir743v2`) with 4 × 45 A AM32 ESC, 3–6S | BMI088 + BMI270; SPL06 [M] | 2–3 | 4, plus LED pad | 5 V 2 A, 12 V 2 A | Bluetooth unclear [U] | 10 g, 25.5 mm M3 | [$104.99 Pyrodrone](https://pyrodrone.com/products/micoair-h743-v2-aio-45a-am32-2-6s-flight-controller-esc-25-25mm), [$74.99 MicoAir](https://store.micoair.com/product/micoair743v2-aio-45a/) |
| **MicoAir743v2** (`MicoAir743v2`) | BMI088 + BMI270; SPL06; compass on board [P] | 2 | 7 | 5 V 3 A, 9 V 3 A | **Bluetooth LE** | 10 g, 30.5 mm | [$122.99 with 55 A ESC](https://pyrodrone.com/products/micoair-743-v2-stack-with-h743-bmi088-bmi270-bluetooth-flight-controller-and-2-6s-55a-am32-4in1-esc-30x30mm) |
| **TBS Lucid H7** (`TBS_LUCID_H7`) | 2 × ICM42688; DPS310 (parts vary by batch) [P] | 3 | 9, plus CAN | 5 V 3 A, 9 V 3 A | None | 7 g (US-made version) [S] | [$55.49 RaceDayQuads](https://www.racedayquads.com/products/tbs-lucid-h7-flight-controller-icm42688), [$80.99 US-made](https://www.readymaderc.com/products/details/86342-tbs-lucid-h7-flight-controller-icm42688-ndaa) |
| **GEPRC TAKER H743 Mini** (`GEPRC_TAKER_H743MINI`) | ICM42688-P or LSM6DSK320X; SPL06 [P] | 2 | 4, plus LED pad | 5 V 3 A, 12 V 3 A | Bluetooth on UART8, type not checked | 6.1 g, 20 mm | Not recorded |
| **ARK FPV** (`ARK_FPV`) | IIM-42653 or LSM6DSV32X, heated; BMP390; compass [P] | 2–3 | 5, plus CAN | 5 V 2 A, 12 V 2 A | None | 7.5 g, 36 × 36 mm | [$194.99, US-made](https://arkelectron.com/product/ark-fpv-flight-controller/) |
| MicoAir743-Lite (`MicoAir743-Lite`) | ICM45686; SPA06 [P] | 2 | 11 | Not recorded | Bluetooth | 10 g | Not recorded |

**Looked at and set aside**

- **MicoAir743v3:** newer sensors and CAN, but not in ArduPilot's main code yet; vendor builds only [M]/[P].
- **Matek H743-SLIM V4:** well proven and can update from an SD card, but listed out of stock or discontinued [S].
- **BeastH7v2 55A AIO:** five serial ports, and I2C for the compass takes one of them [P]. Not enough.
- **ARK FPV rev 1:** its LSM6DSV32X sensor needs Copter 4.7.4-beta1 or later [P].

### 1.3 ESCs

| ESC | Rating | Mass, mounting | Price | Use |
|---|---|---|---|---|
| **MicoAir 55A AM32** | 2–6S | 14 g, 20 and 30.5 mm | [$49.99](https://pyrodrone.com/products/micoair-55a-am32-2-6s-4in1-esc-20x20mm-30x30mm) alone | Dragon-L primary |
| **TBS Lucid 6S 60A AM32** | 6S; 70 A for 60 s | 13.8 g, 34 × 44 mm | [$54.95](https://www.team-blacksheep.com/product/lucid-4in1) and up | Dragon-L backup |
| **GEPRC TAKER H60 Mini 60A AM32** | 3–8S | 17 g with heatsink, 20 mm | [$45.99](https://geprc.com/product/geprc-taker-h60-mini-am32-60a-4in1-esc/) | Dragon-S backup |
| ARK 4IN1 50A AM32 | 3–8S, 75 A burst | 14.5 g, 30.5 mm [P] | [$218.50, US-made](https://arkelectron.com/product/ark-4in1-esc/) | US-made option |
| Holybro Tekko32 F4 60A | – | 15.7 g | $79.99, made to order | – |
| Lumenier Razor F4 55A | – | 15 g | $97.49 | – |
| T-Motor F55A Pro III | – | 17.8 g | $130–154 | – |

- **Choose AM32.** BLHeli_32 development and licensing ended in 2024, and ArduPilot's docs name AM32 as the open replacement [P] ([passthrough page](https://ardupilot.org/copter/docs/common-blheli32-passthru.html)).
- 45 A per motor is far more than Dragon-S needs. The AIO was chosen for its processor, ArduPilot support and mass, not its current rating [I].

### 1.4 Why these picks

- **Dragon-S:** the only AIO I found on sale that combines a 2 MB processor, ArduPilot support, enough serial ports, two servo outputs and AM32. It weighs 10 g. Resellers say it ships with ArduPilot loaded [S].
  *Backup:* the GEPRC pair weighs 13 g more and ships with Betaflight, so its first load needs a computer.
- **Dragon-L:** same firmware as Dragon-S, two different IMUs, onboard Bluetooth LE, and retailers list it with ArduPilot loaded [S].
  *Backup:* the TBS pair is lighter, adds CAN, and can update from an SD card without a computer (one extra step, §1.5). It needs a computer once, for the first load.
  *US-made:* ARK FPV + ARK 4IN1, 22 g, about $413.

### 1.5 What works from an iPhone alone

| Task | iPhone only? | How |
|---|---|---|
| First firmware on a MicoAir board | Not needed | Ships with ArduPilot per resellers [S]. Check the version on arrival |
| First firmware on TBS, GEPRC or ARK | **No** | USB and a computer |
| Later updates: Matek H743 | Yes | Copy `ardupilot.abin` to the SD card, then reboot [P] ([guide](https://ardupilot.org/copter/docs/common-install-sdcard.html)) |
| Later updates: TBS Lucid H7 | Yes, with one extra step | Its bootloader supports SD-card flashing, but the official build is not set to produce the `.abin` file [P]. ArduPilot's `make_abin.sh` makes one from the normal `.bin`, which a cloud session can run. Not tried |
| Later updates: MicoAir, ARK, GEPRC | **No** | Their bootloaders do not include SD-card flashing [P] |
| Parameters, compass and accelerometer calibration | Yes | See the two apps below |
| Reverse a motor | Yes | `SERVO_BLH_RVMASK`, with `SERVO_DSHOT_ESC` = 1 for AM32 [P] |
| ESC firmware and settings | **No** | Desktop tools through USB passthrough [P] |
| ELRS binding and receiver settings | Yes | The receiver's own web page at `10.0.0.1` [P] |
| First firmware on an ESP32 | **No**, unless pre-loaded | See §3.5 for a ready-made option |

Two ways to set parameters from an iPhone:

- **[ardupilot-web-configurator](https://github.com/jdenaro98/ardupilot-web-configurator)**: a community web page written for the MicoAir743v2. It runs in the *Bluefy* browser, because Safari has no Web Bluetooth, and handles parameters plus compass and accelerometer calibration [P]. It has **no licence file**, so use it as a tool but do not copy its code.
- **[ArduDeck mobile](https://testflight.apple.com/join/FMPtzrAz)**: a TestFlight beta listed in ArduPilot's docs, with Bluetooth LE, UDP and TCP links and field calibration [P] ([list](https://ardupilot.org/copter/docs/common-choosing-a-ground-station.html)).

**One hour with a borrowed computer removes every "No" above.** Flash the ESP32, update the flight controller and check the ESCs in one sitting.

---

## 2. Sensors and radio

### 2.1 Optical flow and height

| Module | Mass, size | Range | Limits | Price |
|---|---|---|---|---|
| **MicoAir MTF-02P** (Dragon-S) | 1.5 g, 21.6 × 16 × 6.5 mm | 0.02–6 m; 4 m in bright sun | Flow needs >60 lux and ≥8 cm; 7 m/s at 1 m height | [$21.99](https://pyrodrone.com/collections/micoair-products) |
| **MicoAir MTF-01P** (Dragon-L) | 8 g, 33 × 21 × 17 mm | 12 m; 8 m in bright sun | As above | $41.99 |
| MicoAir MTF-02 | – | – | Indoor only | – |
| Matek 3901-L0X | – | 1.2 m | ArduPilot's docs do not recommend it [P] | – |
| ARK Flow MR | – | 50 m | CAN; heavier and dearer | – |

Specifications [M]. Setup without a computer [P] ([ArduPilot guide](https://ardupilot.org/copter/docs/common-mtf-01.html)); one community project confirmed the same settings on an MTF-01 with Copter 4.7.1 [P] ([mtf01-protocol](https://github.com/GlassOnTin/mtf01-protocol)):

`SERIAL4_PROTOCOL` = 32, `SERIAL4_BAUD` = 115, `FLOW_TYPE` = 7, `RNGFND1_TYPE` = 32, `RNGFND1_ORIENT` = 25

- The MTF-02P detects the flight controller's protocol by itself [P] ([test notes](https://github.com/Idorobots/MTF02P-tester)).
- **Check the flow direction before trusting it.** A wrong `FLOW_ORIENT_YAW` can cause a flyaway [P].
- Flow fails over water, plain surfaces and in the dark. Put GPS and flow in separate EKF source sets, with a handset switch to change between them (`RCx_OPTION` = 90) [P].

### 2.2 GPS and compass

| Module | Mass | Compass | Price | Notes |
|---|---|---|---|---|
| **HGLRC M100-5883** (Dragon-S) | 7.7 g, 21 × 21 × 8 mm | QMC5883 | [$20.49](https://www.racedayquads.com/products/hglrc-m100-5883-gps-module-10th-gen) | In stock at two US shops |
| **Matek SAM-M10Q-5883** (Dragon-L) | 7.5 g | QMC5883 | [$40.99](https://www.racedayquads.com/products/matek-sam-m10q-5883-gnss-gps-module) | Named for u-blox's SAM-M10Q module. The HGLRC is a fair substitute; I found no side-by-side test |
| **ARK DAN GPS** (upgrade) | 25 g | IIS2MDC | [$145](https://arkelectron.com/product/ark-dan-gps/) | Dual band, US-made. 25 mA average [P] |
| NewBeeDrone M10Q | 2.2 g | QMC5883 | [about $20](https://newbeedrone.com/products/newbeedrone-m10q-micro-gps-module-with-compass) | Lightest; mixed reviews |
| iFlight BLITZ Mini M10 V2 | 8 g | QMC5883L | [$43.72](https://www.readymaderc.com/products/details/86812-iflight-blitz-mini-m10-gps-v2-20-20mm) | – |

- HGLRC sells "P" and "L" versions with different compass chips. ArduPilot supports both, and this board searches for both [P].
- **The ARK upgrade gains less than it seems by default.** u-blox does not use GPS L5 signals until told to, because the satellites still mark them unhealthy [M]. ArduPilot can override that with `GPS_DRV_OPTIONS` bit 5 [P]. It is worth the money if you fly near cliffs or tall buildings.

**Keep the compass away from the phone.** Published measurements for an iPhone 12 give 190 gauss at 1 mm and 19 gauss at 11 mm [S] ([study](https://www.heartrhythmjournal.com/article/S1547-5271%2821%2901859-2/pdf)). Extrapolated against a horizontal Earth field of about 23 µT [C]:

| Distance | Field from phone | Worst heading error if not calibrated out |
|---|---|---|
| 100 mm | 10 µT | 25° |
| **150 mm (minimum)** | 3 µT | 8° |
| **200 mm (target)** | 1.4 µT | 3° |

This is a simple dipole estimate from two points on one older phone, so measure the real thing. The magnets move with the cradle, so calibration cannot fully remove the effect. If it stays a problem, ArduPilot can estimate heading from GPS motion instead (`EK3_SRC1_YAW` = 8), with extra care on the first takeoff [P] ([guide](https://ardupilot.org/copter/docs/common-compassless.html)).

### 2.3 ExpressLRS radio

| Part | Mass | Price |
|---|---|---|
| **RadioMaster RP1 V2** receiver (Dragon-S) | 2.2 g | [$18.99](https://radiomasterrc.com/products/rp1-expresslrs-2-4ghz-nano-receiver) |
| **RadioMaster RP3 V2** receiver (Dragon-L) | 4.6 g [S] | $19.99–22.99 |
| **RadioMaster Pocket** handset (ELRS version) | 288 g, about 390 g with cells | [$60–82](https://oscarliang.com/radiomaster-pocket/) |
| BETAFPV LiteRadio 4 | 210–218 g | [$33–65](https://oscarliang.com/betafpv-literadio-4/) |

- **The handset can be the camera remote.** ArduPilot passes stick and switch positions to the phone as `RC_CHANNELS` messages [P]. The app can map spare switches to "follow", "orbit" or "take photo".
- Use the normal CRSF protocol for flying. Handset telemetry matters here, because the pilot has no phone on the ground.
- The phone's Bluetooth, the ESP32 and ELRS all share 2.4 GHz. ELRS tolerates this well, and trouble shows as falling link quality [P] ([signal health](https://www.expresslrs.org/info/signal-health/)). Compare link quality with the phone link on and off before flying.

---

## 3. Phone to flight controller

### 3.1 What the link must carry

| Traffic | Unsigned | Signed |
|---|---|---|
| Phone to drone: 25 Hz velocity + gimbal, 1 Hz heartbeat | 2.5 kB/s | 3.2 kB/s |
| Drone to phone: 50 Hz attitude, 20 Hz position, 10 Hz RC | 3.5 kB/s | 4.6 kB/s |

[C], from message sizes in the official MAVLink headers. A 115200 baud port carries 11.5 kB/s each way and 460800 carries 46 kB/s, so bandwidth is not the constraint. Delay and dropouts are.

### 3.2 Options compared

| | Bluetooth LE | USB-C Ethernet (CDC-NCM) | Wi-Fi to an ESP32 |
|---|---|---|---|
| Works without Apple's MFi programme | Yes | Yes | Yes |
| Round trip | 31 ms measured on iPhone 16 [S] | Not measured; expected lowest [I] | Not measured |
| Throughput | 55 kB/s in the same test [S] | Far more than needed | Far more than needed |
| Set-up for the user | Pick the device once | Tap "Trust" when plugged in | Join the network by hand; no internet on it |
| Main weakness | Shares 2.4 GHz with ELRS | Cable crosses a moving cradle; depends on recent library fixes | iOS may leave a network that has no internet |
| Verdict | **Primary** | **Fallback, on the same chip** | Bench use and stopgap |

### 3.3 Bluetooth LE

Apple's rules: connection interval at least 15 ms, supervision timeout 2–6 s [M] ([QA1931](https://developer.apple.com/library/archive/qa/qa1931/_index.html)). The measured figures are from [bleRPC](https://blerpc.net/benchmarks.html), 50 calls at a 15 ms interval. One developer reports packets arriving in batches 30 ms apart on an iPhone 15 Pro [S] ([thread](https://developer.apple.com/forums/thread/806188)), so test on the actual phone.

| Device | Service | Write | Notify | Carries MAVLink? |
|---|---|---|---|---|
| **MicoAir743v2 onboard** | `FFF0` | `FFF1` or `FFF2`; detect at run time | `FFF1` | Yes, 115200 baud on `SERIAL8`, **no pairing** [P] |
| **Nordic UART (use for our ESP32)** | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | `6e400002-…` | `6e400003-…` | Whatever we send |
| SpeedyBee boards | `ABF0` | `ABF1` | `ABF2` | Only after a reverse-engineered handshake [P] ([bridge](https://github.com/dunaevai135/speedybee_ble_bridge)) |
| DroneBridge for ESP32 | `DB32` | `DB33`, slower acknowledged writes | `DB34` | Yes [P] ([source](https://github.com/DroneBridge/ESP32)) |
| HM-10 style modules | `FFE0` | `FFE1` | `FFE1` | Yes, but likely slow [I] |

DroneBridge asks for a 7.5–30 ms interval and a 200 ms timeout, outside Apple's rules [P]. iOS will probably ignore the request [I]. Write our own firmware to Apple's numbers, or patch DroneBridge (Apache 2.0).

### 3.4 USB-C Ethernet

An ESP32-S3 presents itself as a USB network adapter and the app talks UDP to it.

- **iOS 26 broke older code.** The phone got an address on only 20–30% of attempts ([tinyusb #3505](https://github.com/hathach/tinyusb/issues/3505)). A fix was merged on 9 May 2026 ([#3630](https://github.com/hathach/tinyusb/pull/3630)), and testers then reported 101 of 101 connections on an iPhone 17e [P].
- **Use `esp_tinyusb` 3.0.0 or later** (TinyUSB 0.21.0) [P].
- iOS asks for an address once after connecting, so firmware must drop and raise the link ([esp-idf #18079](https://github.com/espressif/esp-idf/issues/18079)) [P].
- The ESP32-S3 works; the C3 and C6 are not supported by this USB library [P].
- **Power:** the iPhone is the USB host and can supply up to 4.5 W [M] ([Apple](https://support.apple.com/en-us/105099)). Run the board from the drone and only sense the phone's voltage. This link does not charge the phone.
- Not tested on iOS 27 [U].

### 3.5 Wi-Fi

- iOS asks for local-network permission, and the first attempt can fail while the prompt is showing [M] ([TN3179](https://developer.apple.com/documentation/technotes/tn3179-understanding-local-network-privacy)).
- The user must approve joining. The app must pin its connection to the Wi-Fi interface, because a network without internet is not the default route [M].
- **Ready-made stopgap: MicoAir WiFi Link.** 5.5 g without antenna, 34.5 × 23.5 × 6 mm, $16.99, firmware already loaded. It passes serial to UDP on **5 GHz** by default, which stays clear of ELRS, and also has Bluetooth LE that MicoAir supports only in its own MicoPilot app [M] ([product page](https://micoair.com/radio_telemetry_micoair_wifi_link/)). Its FCC approval was not checked [U].

### 3.6 Recommendation

1. **Now, no extra hardware:** use Dragon-L's onboard Bluetooth LE for set-up and as the app's first development target.
2. **Primary for flight, both drones:** Bluetooth LE to an ESP32-S3 on `SERIAL1` at 460800 baud, with our own small firmware. One code base then serves both drones, with pairing and link statistics.
3. **Fallback:** USB-C Ethernet from the same ESP32-S3.
4. **Stopgap for Dragon-S** until that firmware exists: MicoAir WiFi Link.
5. **Set-up route with no custom parts:** ELRS in MAVLink mode, through the RadioMaster Pocket's built-in Wi-Fi to the iPhone (UDP 14550) [P] ([docs](https://www.expresslrs.org/software/mavlink/)). Not tested with an iOS app. It needs 460800 baud on the flight controller port, while ArduPilot's default is 57600 [P], so make the first connection another way.

**Dragon-L may not need the ESP32.** If the onboard Bluetooth passes a 10-minute test at 25 Hz with no gap over 300 ms (my threshold [I]), leave it out and save about 9 g and $22.

**Safety rules for the link**

- **The bridge must never send ground-station heartbeats itself.** Only the app may. Otherwise ArduPilot cannot tell that the app has crashed.
- **Turn on MAVLink signing before flying near people.** With a key set, ArduPilot rejects unsigned commands on every port except USB, apart from radio status messages [P] ([source](https://github.com/ArduPilot/ardupilot/blob/master/libraries/GCS_MAVLink/GCS_Signing.cpp)). Set the key somewhere private, disarmed. The web configurator does not support signing, so finish set-up first.
- If the onboard Bluetooth is not used in flight, turn it off.

---

## 4. Reusable software

### 4.1 MAVLink on iOS

| Option | State | Verdict |
|---|---|---|
| **Official C headers** ([c_library_v2](https://github.com/mavlink/c_library_v2)) | Regenerated 24 December 2026, includes ArduPilot messages; generated code is MIT-licensed [P] ([terms](https://github.com/ArduPilot/pymavlink/blob/master/COPYING)) | **Use.** Wrap in a Swift package |
| Small Swift codec of our own | About 15 messages needed | Reasonable alternative |
| MAVSDK-Swift | Last commit October 2023, UDP only, PX4-centred [P] ([repo](https://github.com/mavlink/MAVSDK-Swift)). A December 2026 update ([#227](https://github.com/mavlink/MAVSDK-Swift/pull/227)) is unmerged and not flight-tested | Avoid |
| pymavlink's Swift generator | MAVLink 1 and Swift 3 only [P] | Avoid |

**Building an iOS app without a Mac** needs the Apple Developer Program ($99 a year), a hosted Mac such as GitHub Actions, and TestFlight [S].

### 4.2 Sending velocity and yaw in GUIDED mode

From ArduPilot's source and [developer docs](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html) [P]:

- Use `SET_POSITION_TARGET_LOCAL_NED` with frame `LOCAL_NED`, and rotate from phone to world axes in the app. The body frames are deprecated, and an unsupported frame makes the drone stop and hold.
- `type_mask` for velocity plus yaw rate: **1479**.
- A yaw command without a velocity makes the drone stop and hold. To turn on the spot, send zero velocity with the yaw rate.
- `GUID_TIMEOUT` stops the drone when commands stop. Default 3 s, minimum 0.1 s. **Use 0.5–1 s.**
- GUIDED accepts a position estimate from either GPS or optical flow [P], so it should work under trees [I]. Test this in simulation.
- **Roll and pitch sticks do nothing in GUIDED.** The yaw stick still works. The pilot takes over with the flight-mode switch.
- Suggested rule: only the pilot's switch can enter GUIDED. The app never changes modes [I].

ArduPilot's own Follow mode does not help. It follows a transmitter carried by the subject, and here the phone is on the drone [I]. Tracking has to be visual.

### 4.3 What happens when the phone stops

From [source](https://github.com/ArduPilot/ardupilot/blob/master/ArduCopter/events.cpp) and the [failsafe guide](https://ardupilot.org/copter/docs/gcs-failsafe.html) [P]:

| Setting | Default | Suggested |
|---|---|---|
| `FS_GCS_ENABLE` | 0 (off) | 7: brake, or land if it cannot |
| `FS_GCS_TIMEOUT` | 5 s | 2 s (the minimum) |
| `FS_OPTIONS` | 16 | 16: ignore phone loss while the pilot is flying by hand |
| `MAV_GCS_SYSID` | 255 | 255, and the app uses the same number |

- The failsafe never triggers if the app never connected. The app should check for this before takeoff.
- After the link returns, the drone **stays** in the failsafe mode. The pilot must re-enter GUIDED.
- Braking beats return-to-home for Dragon-S, because return-to-home can climb into a tree canopy [I].

### 4.4 Driving the cradle

From source and the [gimbal guide](https://ardupilot.org/copter/docs/common-camera-gimbal.html) [P]:

- `MNT1_TYPE` = 1, `SERVO5_FUNCTION` = 7 (pitch), `SERVO6_FUNCTION` = 8 (roll, Dragon-L).
- Command with `GIMBAL_MANAGER_SET_PITCHYAW`, in radians. **Send yaw = 0 (not NaN) and both rate fields as NaN.** Other combinations can be ignored without any error.
- **Do not use `MAV_CMD_DO_MOUNT_CONTROL`.** On a mount without a pan axis, its yaw value turns the whole drone.
- The mount updates at 50 Hz in 1 µs steps and has no position feedback. It reports the commanded angle.
- `MNT1_LEAD_PTCH` and `MNT1_LEAD_RLL` compensate for servo lag.

### 4.5 Phone position data into ArduPilot

| Source | Usable? |
|---|---|
| iPhone GPS through `GPS_INPUT` | **No.** ArduPilot needs about 5 updates a second [P]; iPhones give about one [I] |
| ARKit pose through `ODOMETRY` | Possible in principle: at least 4 Hz, `VISO_TYPE` = 1 or 3, `EK3_SRCx` = 6 [P] |
| ARKit during filming | **No.** Only one session can use the camera [S] ([Apple forum](https://developer.apple.com/forums/thread/677731)) |

ARKit tracks well by hand: 0.02–0.04 m/s relative error and the best of four systems tested [S] ([Sensors 2022](https://www.mdpi.com/1424-8220/22/24/9873)). The known risk in flight is vibration. ArduPilot's own guide for a similar tracking camera says to isolate it, keep height on the barometer, and realign heading before takeoff [P] ([guide](https://ardupilot.org/copter/docs/common-vio-tracking-camera.html)). Treat it as a later indoor experiment.

### 4.6 Video stabilisation and tracking

- Record the stabilised stream, but track on an unstabilised one, because stabilisation adds delay and crops the picture [I].
- The strongest cinematic modes use a longer look-ahead and a larger crop [M].
- Read the lens field of view at run time (`videoFieldOfView`) instead of assuming it.

### 4.7 Remote ID and licences

Use a purchased module and leave ArduPilot's OpenDroneID off, as the regulations report explains. [ArduRemoteID](https://github.com/ArduPilot/ArduRemoteID) (last commit February 2025) is for bench use only.

| Project | Licence [P] |
|---|---|
| ArduPilot; ArduRemoteID | GPL v3; GPL v2 or later |
| DroneBridge for ESP32 | Apache 2.0 |
| TinyUSB, mtf01-protocol, SpeedyBee bridge | MIT |
| MAVSDK-Swift | BSD 3-clause |
| ardupilot-web-configurator | **None stated.** Do not copy code |

That last repository also holds a starting tune for a 7-inch 6S quad on the MicoAir743v2: roll and pitch P 0.09, I 0.09, D 0.0025, gyro filter 57 Hz, and a motor-RPM notch filter. It calls itself a starting point and includes no flight logs. Compare it with our own simulation; do not fly it as is.

---

## 5. Prior art

### 5.1 What others built

| Project | What it was | What happened |
|---|---|---|
| **xCraft PhoneDrone Ethos** (2015) | 350 g quad, phone flat with a mirror, up to 200 g payload, 15–20 min claimed | 1,296 backers. By its own updates, about a dozen test units by 2018, then the manufacturer dropped the run. Closed in 2019 [S] ([Kickstarter](https://www.kickstarter.com/projects/137596013/phonedrone-ethos-a-whole-new-dimension-for-your-sm/posts/2422978), [review](https://www.helicomicro.com/2015/11/02/phonedrone-ethos/)) |
| **Flone** (2013) | Open plywood frame, Bluetooth control, latex phone mount, 200 g payload | Worked as a teaching project [S] ([repo](https://github.com/aeracoop/flone)) |
| **Penn and Qualcomm** (2015) | One phone does all sensing, vision and control | Flew autonomously, indoors [S] ([IEEE Spectrum](https://spectrum.ieee.org/a-smartphone-is-the-brain-for-this-autonomous-quadcopter)) |
| **TU Wien SmartCopter** (2014) | Phone for vision, separate microcontroller for balance | Flew, but needed markers on the ground [S] ([project](https://www.ims.tuwien.ac.at/projects/smartcopter)) |
| **Phone as flight computer** (2025) | 58 cm quad | Held position inside a 96 cm circle 95% of the time [S] ([paper](https://arxiv.org/abs/2501.10752)) |
| **iPhone 16 Pro on a 7-inch FPV quad** (2024) | Closest match to Dragon-L | Phone "caught the wind like a sail"; vibration and stabilisation caused wobble, and turning enhanced stabilisation off made it worse [S] ([9to5Mac](https://9to5mac.com/2024/10/15/iphone-filmmaker-says-iphone-16-pro-not-a-big-upgrade-talks-drone-footage/)) |
| **iPhone 5s on 3DR IRIS** (2013–16) | Survey photography | A damping frame removed about 90–95% of the rolling-shutter distortion [S] ([method](https://iphonedroneimagery.com/project-methodology/uas-equipment/)) |

### 5.2 Lessons, most important first

1. **Isolate the phone from vibration.** It caused the wobble and the distortion above. Apple also warns that strong, sustained vibration can permanently degrade the camera's stabilisation and autofocus [S] ([report](https://www.macrumors.com/2021/09/10/iphone-camera-vibration-damage-motorcyles/)). Soft-mount the whole cradle and balance the props. ArduPilot's RPM notch filter helps the flight controller, not the camera.
2. **Keep balance and failsafes off the phone.** The project that used only a phone for flight control held position loosely, and the vision projects needed markers or an indoor room. A phone app can also crash or be paused. A separate flight controller with GPS and flow is the right split.
3. **A flat phone is a sail.** A 150 × 72 mm phone face-on to 20 m/s wind sees about 3.1 N [C]. Include this in the wind simulation. The force is the same in portrait and landscape, but landscape roughly halves the lever arm on the tilt servo [I].
4. **Plan for heat.** Apple's operating limit is 35 °C, and a hot phone may disable camera features [M] ([Apple](https://support.apple.com/en-us/118431)). Desert summer afternoons exceed that. Leave the back open to prop wash and dim the screen. On a thermal warning the app should end the shot and hover, so the pilot can bring the drone home.
5. **Design for 250 g.** Both older products stopped at 200 g, which today's Pro Max phones exceed.
6. **PhoneDrone failed at manufacturing and money**, not because a drone cannot carry a phone. I found no independent flight test of it, so its 15–20 minute claim is unproven.
7. **Keep the props out of frame.** See below.

**Prop clearance rule** [C], for landscape 16:9 video. A prop tip stays out of frame if it is no further ahead of the lens than its offset from the lens axis times this factor. Meeting either column is enough. Check it over the cradle's full tilt range, and swap the columns for portrait.

| Lens | Offset to the side | Offset above or below |
|---|---|---|
| 24 mm main | × 1.4 | × 2.5 |
| 13 mm ultra-wide | × 0.75 | × 1.3 |

Example: with the ultra-wide, a tip 80 mm to the side may sit at most 60 mm ahead of the lens.

---

## 6. Cradle servos

| Servo | Mass | Torque | Speed (60°) | Deadband | Price |
|---|---|---|---|---|---|
| **KST X08H Plus** | 9.5 g | 5.3 kg·cm at 8.4 V, 3.8 at 6 V | 0.09 s at 8.4 V | 2 µs, one listing | [$39.99](https://kstservos.com/products/x08h-plus-horizontal-lug-servo-5-3kg-cm-0-09s-9-5g-8mm) |
| BlueBird BMS-A10H | 7.4 g | 3.2 at 8.4 V | 0.07 s | 2 µs | [$42–46](https://www.blue-bird-model.com/products_detail/73.htm) |
| BlueBird BMS-127WV+ | 11 g | about 5.3 at 8.4 V | 0.11 s | 2 µs (older 127WV) | [from $23.99](https://www.blue-bird-model.com/products_detail/413.htm) |
| Emax ES08MD II | 12 g | 2.0 at 6 V | 0.10 s | Not found | [$10.49–13.49](https://www.racedayquads.com/products/emax-es08md-ii-12g-digital-metal-gear-servo) |
| Savox SH-0257MG | 14 g | 2.2 at 6 V | 0.09 s | Not found | $35.99 |

[M]/[S]

- **Torque is ample.** A 249 g phone mounted 20 mm off its balance point needs 0.5 kg·cm, and a 20 m/s wind adds about 0.5 [C].
- **Fineness is the limit.** Over a typical 100° of travel, 1 µs is about 0.1°, or 4.6 pixels at 4K with the main lens [C]. Gearing the servo down about 2:1 would halve the step at the cost of range and speed [I].
- The Emax servo is a fair low-cost choice for the first prototype.

**Existing designs:** [OpenMaG](https://yashturkar.medium.com/openmag-a-simple-gimbal-for-uav-mapping-b3a07c2968df) (one servo, two printed parts) is the closest pattern for Dragon-S. [OpenGimbal](https://mstefan99.com/projects/gimbal) covers phones, with servo and brushless versions, but is still in development. I found no finished drone cradle for a phone, so this part must be designed.

---

## 7. iPhone facts

Mass and size from Apple's specification pages [M]. "As …" means assumed equal to the sister model [I].

| Model | Mass | W × H × D (mm) | Rear lenses (35 mm equivalent) | LiDAR | UWB | USB |
|---|---|---|---|---|---|---|
| [15](https://support.apple.com/en-us/111831) | 171 g | 71.6 × 147.6 × 7.80 | 26, 13 | No | 2nd gen | 2 |
| [15 Plus](https://support.apple.com/en-us/111830) | 201 g | 77.8 × 160.9 × 7.80 | As 15 | No | As 15 | As 15 |
| [15 Pro](https://support.apple.com/en-us/111829) | 187 g | 70.6 × 146.6 × 8.25 | 24, 13, 77 | Yes | Not checked | 3 |
| [15 Pro Max](https://support.apple.com/en-us/111828) | 221 g | 76.7 × 159.9 × 8.25 | 24, 13, 120 | Yes | Not checked | 3 |
| [16](https://support.apple.com/en-us/121029) | 170 g | 71.6 × 147.6 × 7.80 | 26, 13 | No | Not checked | 2 |
| [16 Plus](https://support.apple.com/en-us/121030) | 199 g | 77.8 × 160.9 × 7.80 | As 16 | No | Not checked | As 16 |
| [16 Pro](https://support.apple.com/en-us/121031) | 199 g | 71.5 × 149.6 × 8.25 | 24, 13, 120 | Yes | 2nd gen | 3 |
| [16 Pro Max](https://support.apple.com/en-us/121032) | 227 g | 77.6 × 163.0 × 8.25 | As 16 Pro | As 16 Pro | As 16 Pro | As 16 Pro |
| [16e](https://support.apple.com/en-us/122208) | 167 g | 71.5 × 146.7 × 7.80 | 26 only | No [I] | Not checked | 2 |
| [17e](https://support.apple.com/en-us/126470) | 169 g | 71.5 × 146.7 × 7.80 | One 48 MP camera | No | None listed | 2 |
| [17](https://support.apple.com/en-us/125089) | 177 g | 71.5 × 149.6 × 7.95 | 26, 13 | No | 2nd gen | 2 |
| [Air](https://support.apple.com/en-us/125092) | **165 g** | 74.7 × 156.2 × 5.64 | 26 only | No | 2nd gen | 2 |
| [17 Pro](https://support.apple.com/en-us/125090) | 206 g | 71.9 × 150.0 × 8.75 | 24, 13, 100 | Yes | 2nd gen | 3 |
| [17 Pro Max](https://support.apple.com/en-us/125091) | 233 g | 78.0 × 163.4 × 8.75 | 24, 13, 100 | Yes | 2nd gen | 3 |
| [18 Pro](https://support.apple.com/en-us/148590) | 211 g | 71.9 × 150.0 × 8.75 | 24 (variable aperture), 100; ultra-wide not checked | Yes | 2nd gen | 3 |
| [18 Pro Max](https://support.apple.com/en-us/148591) | **249 g** | 78.0 × 163.4 × 8.75 | As 18 Pro | Yes | As 18 Pro | 3 |

US masses are shown. The 17 Pro and 17 Pro Max are 2 g lighter in some countries. The foldable iPhone Duo is about 254 g [U] and was not studied.

**The Air and the "e" models have no ultra-wide lens**, so wide scenery shots are not possible with them.

**Field of view, before any stabilisation crop** [C]

| Lens | 4:3 photo, horizontal × vertical | 16:9 video, horizontal × vertical |
|---|---|---|
| 13 mm | 106° × 90° | 106° × 74° |
| 24 mm | 72° × 57° | 72° × 44° |
| 26 mm | 67° × 53° | 67° × 41° |
| 77 mm | 25° × 19° | 25° × 14° |
| 100 mm | 20° × 15° | 20° × 11° |
| 120 mm | 16° × 12° | 16° × 9° |

**Centre of the main camera**, seen from the back

| Model | From top edge | From left edge | Thickness at camera bump |
|---|---|---|---|
| 17 Pro, 17 Pro Max | 33.61 mm | 14.37 mm | 13.18 mm (17 Pro) |
| 16 Pro, 16 Pro Max | 33.41 mm | 14.17 mm | Not found |
| 15 Pro, 15 Pro Max | 33.41 mm | 14.17 mm | About 12.3 mm (Pro Max) |
| 17 | 31.34 mm | 13.62 mm | Not found |
| Air | 16.29 mm | 16.29 mm | About 11.3 mm |
| 16e, 17e | 13.32 mm | 13.32 mm | Not found |

These come from a third-party copy of Apple's drawings [S]. **Check Apple's [official drawing](https://developer.apple.com/accessories/dimensional-drawings/) for the exact model before cutting the cradle.** I found no figures for the 15, 16 or 18 series here.

---

## 8. Avionics bill of materials

Excludes motors, props, frame, battery, cradle structure and phone. "e" marks an estimated mass or price.

**Dragon-S**

| Item | Mass (g) | Price |
|---|---|---|
| MicoAir743v2-AIO-45A | 10.0 | $104.99 |
| HGLRC M100-5883 | 7.7 | $20.49 |
| MicoAir MTF-02P | 1.5 | $21.99 |
| RadioMaster RP1 V2 | 2.2 | $18.99 |
| ESP32-S3 board (Seeed XIAO) | 3.0 e | $12.50 e |
| Short USB-C lead to phone | 6.0 e | $10.00 e |
| KST X08H Plus × 1 | 9.5 | $39.99 |
| Servo regulator, 5–6 V 3 A | 3.0 e | $8.00 e |
| Dronetag BS Remote ID | 5.0 | $89.00 |
| microSD card | 0.5 e | $8.00 e |
| Wiring, connectors, capacitor | 10.0 e | $10.00 e |
| **Total** | **58.4** | **$343.95** |

**Dragon-L**

| Item | Mass (g) | Price |
|---|---|---|
| MicoAir743v2 + 55A AM32 stack | 24.0 | $122.99 |
| Matek SAM-M10Q-5883 | 7.5 | $40.99 |
| MicoAir MTF-01P | 8.0 | $41.99 |
| RadioMaster RP3 V2 | 4.6 | $22.99 |
| ESP32-S3 board (Seeed XIAO) | 3.0 e | $12.50 e |
| Short USB-C lead to phone | 6.0 e | $10.00 e |
| KST X08H Plus × 2 | 19.0 | $79.98 |
| Servo regulator, 5–6 V 3 A | 3.0 e | $8.00 e |
| Dronetag BS Remote ID | 5.0 | $89.00 |
| microSD card | 0.5 e | $8.00 e |
| Wiring, connectors, capacitor | 15.0 e | $12.00 e |
| **Total** | **95.6** | **$448.44** |

| Variation | Effect |
|---|---|
| Dragon-L with ARK DAN GPS | 113.1 g, $552.45 |
| Dragon-L using onboard Bluetooth only (no ESP32 or lead) | 86.6 g, $425.94 |
| Dragon-S with Emax ES08MD II servo | 60.9 g, $317.45 |
| Handset: RadioMaster Pocket + 2 cells | about $98 |
| **Both drones and handset, one Remote ID module moved between them** | **about $801** |
| Both drones and handset, two modules | about $890 |

**Power:** about 2–3 W without servos [I], from the parts with published currents. Small next to hover power, but not measured.

---

## 9. Wiring and port plan

### 9.1 Serial ports (same firmware on both drones)

| Port | Dragon-S (AIO) | Dragon-L (30.5 mm board) | Settings |
|---|---|---|---|
| USB (`SERIAL0`) | Maintenance | Maintenance | Default |
| UART1 (`SERIAL1`) | **ESP32-S3 phone bridge** | **ESP32-S3 phone bridge** | Protocol 2, baud 460 |
| UART2 (`SERIAL2`) | Spare | Spare | Protocol −1 (default is video overlay) |
| UART3 (`SERIAL3`) | **GPS** | **GPS** | Protocol 5 |
| UART4 (`SERIAL4`) | **MTF-02P** | **MTF-01P** | Protocol 32, baud 115 |
| UART5 (`SERIAL5`) | Spare | Spare | Protocol −1 |
| UART6 (`SERIAL6`) | **ELRS RP1**, CRSF | **ELRS RP3**, CRSF | Protocol 23; `RC_OPTIONS` = 8480 |
| UART7 (`SERIAL7`) | Not present | ESC telemetry, receive only | Protocol 16 |
| UART8 (`SERIAL8`) | Spare, or Bluetooth if fitted | Onboard Bluetooth LE | Protocol 2, baud 115 |
| I2C | Compass in GPS module | Compass in GPS module | Detected automatically |

`RC_OPTIONS` = 8480 is the default (32) plus CRSF telemetry passthrough (256) and the ELRS 420k baud rate (8192) [P].

**Warning:** on the 30.5 mm board, pin 1 of the video connector on UART2 carries **9 V** [P]. Never plug a 5 V part into it.

### 9.2 Outputs

| Output | Use | Settings |
|---|---|---|
| 1–4 | Motors, two-way DShot | `MOT_PWM_TYPE` = 5 (DShot300), `SERVO_BLH_BDMASK` = 15, `SERVO_DSHOT_ESC` = 1 |
| 5 | Cradle tilt | `SERVO5_FUNCTION` = 7 |
| 6 | Cradle roll (Dragon-L) | `SERVO6_FUNCTION` = 8 |

- Outputs 5 and 6 form their own timer group, separate from the motors, so servo pulses and DShot do not conflict [P].
- **Set the motor order yourself; do not trust the default.** The board's definition file tries to select Betaflight X numbering, but uses a name (`HAL_FRAME_TYPE`) that ArduPilot never reads. The real default is therefore ArduPilot X [P]. The two orders differ, and a mismatch flips the drone at takeoff. Set `FRAME_CLASS` = 1 and `FRAME_TYPE` = 12 for Betaflight wiring or 1 for ArduPilot wiring, then run the motor test with props off.
- Dragon-S: set `BATT_AMP_PERVLT` to 14.14. The firmware default of 40.2 is for the other board [M]/[P].

### 9.3 Power

```
Battery ─┬─ ESC ── motors          (capacitor across the ESC battery pads)
         ├─ FC 5 V rail ── GPS, flow sensor, ELRS receiver, ESP32-S3, Remote ID
         └─ separate 5–6 V, 3 A regulator ── cradle servos only

ESP32-S3 ── UART (3.3 V logic) ── FC UART1
         └─ USB-C data + voltage sense ── iPhone (no charging)
```

- **Do not power servos from the flight controller.** The Dragon-S board's 5 V rail is limited to 2 A, and a stalled servo could reset it.
- Remote ID takes power only, with no data wire. Mount it with a clear view of the sky.

### 9.4 Placement

- Phone at the front. GPS and compass at the tail, raised, **at least 150 mm from the phone** and 200 mm on Dragon-L.
- ELRS antennas away from the phone and the ESP32.
- Flow sensor facing straight down with nothing in its view.

### 9.5 Handset switches

| Switch | Function |
|---|---|
| Three-position | Flight mode: AltHold / Loiter / GUIDED |
| Two-position | Return to launch (`RCx_OPTION` = 4) |
| Guarded | Motor emergency stop (31) |
| Two-position | GPS or optical flow (90) |
| Arm | Arm and disarm (153) |
| Spare switches | Read by the app: follow, orbit, take photo |

### 9.6 Small custom board (optional, serves both drones)

- ESP32-S3-MINI module, chosen as a pre-certified radio (confirm its FCC ID)
- USB-C socket with 5.1 kΩ resistors on both CC pins, phone-voltage sensing and ESD protection
- 5–6 V, 3 A servo regulator
- JST connectors for UART1, GPS, flow, receiver, Remote ID and two servos

Roughly 35 × 25 mm and 5–6 g [I]. It replaces the XIAO, the servo regulator and much of the wiring. Prove the design with the off-the-shelf parts first.

### 9.7 First power-up, props off

1. Check the ArduPilot version and that the target is `MicoAir743v2`.
2. Tilt the drone by hand and confirm the horizon matches in every direction. **Critical on Dragon-S, whose board mounts at 45°.** Set `AHRS_ORIENTATION` only if it does not match.
3. Set `FRAME_CLASS` and `FRAME_TYPE`, then confirm motor order and direction one motor at a time.
4. Check flow direction and height by moving the drone over textured ground.
5. Watch the heading while the cradle moves through its full range with the phone fitted.
6. Record ELRS link quality with the phone link off, then on.
7. Run the phone link at 25 Hz for 10 minutes and log the longest gap.
8. Force-quit the app in GUIDED, in the simulator first and then tethered. The drone must stop following the last command within 1 s and switch to Brake within 2–3 s.
9. Confirm the mode switch leaves GUIDED every time.
