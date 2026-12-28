# Dragon

Two home-built camera drones that carry an iPhone Pro, without a case, as their only camera. The phone also
finds and follows its owner, plans the shots and watches for obstacles. A small flight controller keeps the
drone stable and brings it down when the phone fails.

**Nothing in this repository has been built or flown.** Every number comes from a model, a simulator or a data
sheet, and each document says which. The checks made here can miss things. Before you order the circuit boards
or the frame parts, and before the first flight, have someone qualified look at them with you: a person who
builds and flies ArduPilot multirotors, and for the boards someone who designs electronics.

## The two drones

| | Dragon-S | Dragon-L |
|---|---|---|
| For | close, low and slow: trails, courtyards, small places | wind, height, wide scenery |
| Propellers | four of 90 mm, inside ring guards, with a guard of thin bars above each; open from below | four of 7 inches, open |
| Battery | 4 cells | 6 cells |
| Built | first | later; designed to the same level |

Sizes, masses, flying times and rated winds: [docs/DESIGN.md](docs/DESIGN.md), section 2.

## How it works

- The **iPhone** rides in a tilting cradle. The app sees the owner through the camera, takes commands by voice
  through AirPods and by gestures, and sends the flight controller a velocity twenty times a second.
- The **flight controller** runs stock ArduCopter with one small guard script. When the phone goes quiet it
  hovers, then flies back along its own path and lands.
- The **Dragon Link** board joins the two: Bluetooth to the phone, a serial line to the flight controller,
  power for the cradle servo, and the obstacle sensors (a scanning LiDAR; a ring of close-range sensors is an
  option).
- A **stop switch** in the owner's pocket can do two things only: land the drone now, or stop its motors.
  Nobody flies the drone by hand.

## Where to start

| You want to | Read |
|---|---|
| Understand the design and what each claim rests on | [docs/DESIGN.md](docs/DESIGN.md) |
| See what it costs and what to order when | [docs/BOM.md](docs/BOM.md) |
| Build it | [docs/build-guide.md](docs/build-guide.md) |
| Test it, from the bench to the first flights | [docs/flight-test-plan.md](docs/flight-test-plan.md) |
| Fly it legally in the US | [docs/research/us-regulations.md](docs/research/us-regulations.md) |

## What is in the repository

| Folder | What | How it was checked here |
|---|---|---|
| `sizing/` | Performance model: hover power, flying time, thrust, wind | `python -m pytest -q sizing/tests` |
| `sim/` | Both drones in the ArduPilot simulator, in wind, turbulence and gusts | `sim/run_all.sh` (about an hour) |
| `ardupilot/` | Flight-controller settings, guard script, set-up steps | `cd ardupilot/tests && python test_config_sitl.py`: simulated flights of the real settings, also with the phone dead, the battery low, GPS lost and the stop switch used |
| `core/` | Tracking, shot planning and obstacle handling, in C++ | unit tests (`ctest`) and simulated flights (`core/sim/run_all.py`) |
| `firmware/link/` | Firmware of the Dragon Link board (ESP32-S3) | tests on a PC, a build for the chip, flights through the simulator |
| `hardware/pcb/` | Circuit boards: Dragon Link and the sensor pods (KiCad) | electrical and design-rule checks |
| `hardware/cad/` | Airframes: parts, drawings, files for ordering | fit, balance and strength checks in CAD |
| `ios/` | The iPhone app | unit tests, a build for the iPhone, flights through the simulator |
| `docs/` | Design, costs, build guide, test plan, research | |

Each folder has its own README with the details and the limits of what was checked. The checks run again on
GitHub at every change (`.github/workflows/`).

## What only the real thing can show

Real thrust and mass, vibration, how far the sensors see in sunlight, the radio links, the tuning, and every
flight. The test plan takes these one stage at a time, and says at each stage when to stop and ask for help.

## Licence

MIT, see [LICENSE](LICENSE). It covers this project's own files: code, circuit boards, airframe files and
documents. It gives no warranty, and this is a design that has never flown.

Material from others keeps its own licence:

- ST's sensor driver in `firmware/link/esp/components/vl53l7cx/st/`: BSD-3-Clause, see the files there.
- The test framework `core/tests/doctest.h`: MIT, see the file's header.
- Library parts used in the circuit boards: [hardware/pcb/README.md](hardware/pcb/README.md), section 11.
