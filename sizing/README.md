# Sizing model

Answers three questions for each drone: how much power to hover, how long it
flies, and how much wind it can hold position in.

```
python -m venv .venv && .venv/bin/pip install -r sizing/requirements.txt
.venv/bin/python -m pytest sizing/tests        # 23 physics and consistency checks
.venv/bin/python sizing/run_sizing.py          # tables + sizing/results/*.png, sizing.json
```

## How it works

| Piece | Method | File |
|---|---|---|
| Hover power | Interpolates measured thrust-stand points (thrust, electrical watts), so motor, ESC and prop losses are whatever the bench saw | `dragon_sizing/propulsion.py`, `bench/*.yaml` |
| Thin air | Same thrust in thinner air needs the same torque at higher speed: power scales with 1/sqrt(density). Full-throttle thrust scales with density^0.6 because a voltage-limited motor speeds up as the load falls | `propulsion.py`, `atmosphere.py` |
| Battery | Constant-power load on a pack with internal resistance. Thrust is never counted on below 2.7 V per cell (Li-ion) or 3.3 V (LiPo) under load, and thrust that must be *held* also stays inside the autopilot's limiter: min(`MOT_BAT_CURR_MAX`, (rest voltage - `MOT_BAT_VOLT_MIN`) / resistance), which ArduCopter applies over about 5 s. Every figure is given mid pack and with 20 % left | `battery.py`, `performance.py` |
| Wind hold | Level-flight trim: thrust tilted into the wind balances weight, airframe drag (separate head-on and top-down drag areas), the phone as a flat plate held upright by its cradle, and rotor in-plane drag `k*sqrt(rho*A*T)*V` | `performance.py` |
| Power in wind | Glauert momentum theory for induced velocity in edgewise flow, plus work against drag and a profile-power term taken from the bench data that grows with rpm cubed (a fixed-pitch prop spins faster when the wind blows through the tilted disc) | `propulsion.py` |

Limits checked in wind: lean angle (autopilot limit), thrust needed versus 75 %
of the thrust that can be held in that airflow (the rest is kept for control),
and battery current against the autopilot's limiter.

## Results (iPhone 18 Pro, 211 g, the heaviest Pro)

| | Battery | Take-off mass | Hover | Hover time | Filming time | Thrust/weight: burst; held mid pack / 20 % left | Steady wind held: mid pack / 20 % left |
|---|---|--:|--:|--:|--:|--:|--:|
| Dragon-S | 4S LiPo 1800 mAh: its only pack | 912 g | 295 W | 4.3 min | 3.1 min | 2.3; 2.1 / 2.1 | 12.0 / 12.0 m/s |
| Dragon-S | *4S Li-ion 3000 mAh: dropped* | *915 g* | *296 W* | *7.0 min* | *5.6 min* | *1.6; 1.3 / 1.2* | *none: too little thrust* |
| Dragon-L | 6S Li-ion 4500 mAh: its standard pack | 1,400 g | 277 W | 16.8 min | 14.8 min | 2.5; 2.2 / 1.94 | 17.7 / 16.0 m/s |
| Dragon-L | 6S LiPo 2200 mAh: wind and cold | 1,322 g | 258 W | 9.1 min | 7.5 min | 3.7; 3.1 / 3.1 | 22.4 / 22.2 m/s |
| Dragon-L | 6S LiPo 3300 mAh | 1,501 g | 303 W | 11.6 min | 9.9 min | 3.7; 2.8 / 2.8 | 22.2 / 22.1 m/s |

- **Hover time** is a full pack down to 20 % left in still air. **Filming time**
  is a planning figure: until 25 % is left, less one minute for take-off and
  the way back. What a flight really gives depends on the fence: the drone
  turns back when the charge for the way home is reached, and
  `ardupilot/tools/reserve.py` prints the minutes until then.
- **Steady wind held** is where the first limit is reached: the lean limit
  (35 degrees on S, 55 on L) or the thrust the pack can hold. These are
  airspeeds: following someone at 4 m/s into an 8 m/s wind is 12 m/s. Rough
  air takes 3 to 5 m/s off, and 7 to 8 on Dragon-L's LiPo pack
  (`sim/README.md`).
- **Both drones' masses are those of their CAD models** (`hardware/cad/README.md`,
  section 2a) plus 17 g for the wires that are not drawn. Dragon-L's model is
  32 g over its plan, and its drag area half as large again, which costs
  about half a minute and 1 m/s of wind. Dragon-S's model is 156 g over the
  plan: the plan had no scanner (46 g), and the changes after the safety
  review added 72 g, half of it the guards above the propellers. Its Li-ion
  pack, the plan's main pack, was dropped before those changes, when the
  model was 84 g over the plan. At today's weight it would hold 1.3 times the drone's weight mid pack
  and 1.2 near its end, because the limit of 35 A that protects its cells
  holds it back, and its XT30 plug is rated for 15 A where the hover takes
  23 A. `options.yaml` keeps it for the comparison.
- **The changes after the safety review cost Dragon-S flying time.** Their
  72 g, and the air that the guards above the propellers hold back, took the
  hover from 246 W to 295 W and the hover time from 5.2 to 4.3 min; the
  thrust it can hold fell from 2.4 to 2.1 times its weight. A 2200 mAh pack
  would give 5.1 min, but it does not fit the bay (107 x 36 x 29 mm).
- Dragon-L's LiPo packs may give 60 A (`MOT_BAT_CURR_MAX`): that is their
  XT60 plug's rating, not the cells' limit, and it costs 1 m/s of steady wind.

**Rated wind** (what the app allows: mean wind at the drone, with gusts on
top). It is 1 m/s below the highest mean wind that the simulator held in
turbulence and in gusts with 20 % of the pack left (`sim/README.md`):

| | Li-ion pack | LiPo pack |
|---|---|---|
| Dragon-S | none | 7 m/s, gusts to 10 |
| Dragon-L | 10 m/s, gusts to 14 | 13 m/s, gusts to 17 |

The numbers are in `sim/results/ratings.json`, which the simulator's report
writes; the battery reserve and the app read them from there.

Filming time at the rated wind: Dragon-S 2.8 min (7 m/s); Dragon-L 13.0 min
(Li-ion, 10 m/s) or 4.9 min (LiPo 2200, 13 m/s). Strong wind is what the LiPo packs are for, and it costs flight time.
The battery reserve for the way home costs more on top: it is sized for a
return against the rated wind (`ardupilot/tools/reserve.py`), with the battery
current that this model gives there (`results/lean_vs_airspeed.json`).

**Cold.** At 0 C a Li-ion pack's resistance about doubles. Dragon-L then has
thrust/weight 1.5, and 1.2 near the end of the pack, with nothing to spare
for wind. Its Li-ion pack must be at 15 C or warmer at take-off (carry it in
an inside pocket); below about 10 C fly its LiPo pack. Dragon-S's LiPo pack
still holds 1.8 times the weight at 0 C, and 1.6 near its end. That is what
its steepest lean needs and no more, so in the cold carry this pack in an
inside pocket until take-off as well.

**Thin and hot air** (each drone on its standard pack, 20 % left):

| | Dragon-S hover, thrust/weight held, wind | Dragon-L hover, thrust/weight held, wind |
|---|---|---|
| Sea level, 15 C | 295 W, 2.1, 12.0 m/s | 277 W, 1.94, 16.0 m/s |
| Sea level, 35 C | 304 W, 2.0, 12.4 m/s | 286 W, 1.9, 16.1 m/s |
| 1,500 m (Denver), standard day | 316 W, 2.0, 12.9 m/s | 298 W, 1.85, 16.3 m/s |
| 2,000 m, 30 C | 340 W, 1.9, 13.9 m/s | 320 W, 1.76, 16.5 m/s |
| 3,000 m, 25 C | 359 W, 1.8, 14.6 m/s | 337 W, 1.69, 16.6 m/s |
| 4,300 m (Colorado summit), standard day | 364 W, 1.8, 14.9 m/s | 342 W, 1.67, 16.6 m/s |

Thin air costs power and thrust, and with them flying time: Dragon-S hovers
3.5 min instead of 4.3 at 4,300 m. The wind figure does not fall, because drag
falls with the density too. Dragon-S leans to its limit before its thrust runs
out at every height in the table: its steepest lean needs 1.63 times its
weight. A hot day counts like height: 35 C at 600 m is air as thin as at
1,500 m on a standard day.

![Dragon-L in wind](results/dragon_l_wind.png)
![Dragon-S in wind](results/dragon_s_wind.png)

## How sure are these numbers

Nothing has been built. The table below shows how far the results move when
an uncertain input is wrong: hover time, and the steady wind held with 20 %
left, each drone on its standard pack.

| Input changed | Dragon-S | Dragon-L |
|---|---|---|
| As designed | 4.3 min, 12.0 m/s | 16.8 min, 16.0 m/s |
| Airframe 10 % heavier | 4.1 min, 12.2 m/s | 16.1 min, 15.7 m/s |
| Body drag 25 % higher | 4.3 min, 11.4 m/s | 16.8 min, 15.3 m/s |
| Rotor drag 50 % higher | 4.3 min, 10.1 m/s | 16.8 min, 15.4 m/s |
| Hover power 15 % higher | 3.8 min, 12.0 m/s | 14.7 min, 14.0 m/s |
| With the ring of seven short-range sensors (10 g) | 4.3 min, 12.0 m/s | 16.7 min, 15.9 m/s |

Dragon-S leans to its limit before its thrust runs out, so its wind figure
moves with the drag and not with mass or power (a heavier drone even holds a
little more wind at the same lean). Its flying time is what mass and power
cost. Compare the hover current of the first flights with the model's 20.3 A
on a half-used pack (`docs/flight-test-plan.md`, stage 2).

- **Dragon-S hover power is the least certain number: 245 to 355 W, so 3.6 to
  5.2 min down to 20 % left.** The curve comes from a different motor of the same size on a
  ducted test frame; the only part-load test of the chosen motor with a
  3.5-inch prop reads 20 % higher. Test one motor and prop on a scale before
  buying four.
- **What the guards above Dragon-S's propellers cost is an estimate; nobody
  has measured this guard.** Their bars cover 14.9 % of each propeller's
  circle, 6 to 15 mm above the blades. The air reaches them at about half the
  speed it leaves the propeller with, so their drag is the covered share
  times a drag coefficient of 0.85, divided by 4: 3 % of the thrust. The model
  takes half as much again, 5 %, for the blades passing through the bars'
  wakes, and the power that making up for it costs (`guard_max_thrust_factor`
  0.95 and `guard_power_factor` 1.134 with the ring guards' 5 %, in
  `vehicles/dragon_s.yaml`). At 3 % the hover would be 286 W and 4.5 min, at
  8 % 309 W and 4.1 min. The motor test on a scale tells what the bare motor
  takes (`docs/flight-test-plan.md`, stage 0), and the first hover's current
  what motor, ring and guard take together (stage 2).
- **Dragon-L hover power: plus or minus 15 %.** Its curve is a manufacturer
  table for a 7.5-inch 3-blade prop scaled to 7 inches. One outside check: a
  published 7-inch long-range flight implies 390 to 440 W in cruise; the model
  gives 413 W.
- **Rotor in-plane drag** (`k_momentum` 0.25 open props, 0.55 ring guards) is the
  largest unknown for the lean angle. Measurements on guarded rotors give 1.8 to
  2.5 times the drag of an open rotor, hence 0.45 to 0.63. ArduPilot can
  identify it from the first flight logs.
- **Airframe drag areas** are frontal area times a drag coefficient of about 1
  (S: 0.0175 m2 head-on and 0.0353 m2 from above; L: 0.0163 and 0.0247 m2;
  the CAD models' silhouettes without phone and cradle), not CFD or a tunnel. The phone is a flat
  plate, face to the wind: 0.0126 m2 with a coefficient of 1.17. Edge-on to the
  wind it costs almost nothing, which the shot planner uses.
- **Power in wind** uses a first-order model of how much faster a fixed-pitch
  prop must spin when air blows through the tilted disc; expect 20 to 30 %
  error on flight times in strong wind.
- **Masses** are the CAD models', until the parts are weighed; bought frames have come out 60 g over their listing.
- **Li-ion cells**: the model takes the 45 A that the cells' maker states for
  Dragon-L's pack (Molicel P45B). The pack is also sold with other cells:
  check what arrives (`docs/research/propulsion-parts.md`).
- **Motor heat on Dragon-S**: each 18 g motor turns about 23 W into heat at
  hover and 28 to 33 W at the wind limit, an estimated 50 to 75 C and 65 to
  105 C above the air; that is a fifth more than before the guards above the
  propellers. A hover in mild air is within what such motors are run at; long
  holds in strong wind on a hot day are not known to be. Neither motor has a
  published continuous rating: measure the motors after the first hovers
  (`docs/flight-test-plan.md`, stage 2).
- **Pack heat**: Dragon-L's Li-ion pack turns about 17 W into heat at hover
  (13.6 A through 90 milliohm), the LiPo packs 4 to 7 W. How much the air
  takes away is not modelled. Feel the packs after the first flights and let
  a warm pack cool before charging (`docs/flight-test-plan.md`).

An independent review of this model (thrust limits, battery limiter, masses,
cold packs) led to the present numbers; earlier figures were higher because
they let the pack sag below what the cells and the autopilot allow.

Sources for every bench point and part mass: `docs/research/propulsion-parts.md`.
