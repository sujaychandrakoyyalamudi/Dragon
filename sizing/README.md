# Sizing model

Answers three questions for each drone: how much power to hover, how long it
flies, and how much wind it can hold position in.

```
python -m venv .venv && .venv/bin/pip install -r sizing/requirements.txt
.venv/bin/python -m pytest sizing/tests        # 22 physics and consistency checks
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
| Dragon-S | 4S LiPo 1800 mAh: its standard pack | 841 g | 246 W | 5.2 min | 3.9 min | 2.6; 2.4 / 2.4 | 12.0 / 12.0 m/s |
| Dragon-S | 4S Li-ion 3000 mAh: calm days, low places | 844 g | 247 W | 8.4 min | 6.9 min | 1.9; 1.5 / 1.4 | 9.0 / 8.3 m/s |
| Dragon-L | 6S Li-ion 4500 mAh: its standard pack | 1,393 g | 276 W | 16.9 min | 14.9 min | 2.5; 2.2 / 1.95 | 17.7 / 16.0 m/s |
| Dragon-L | 6S LiPo 2200 mAh: wind and cold | 1,308 g | 254 W | 9.2 min | 7.6 min | 3.7; 3.1 / 3.1 | 22.4 / 22.3 m/s |
| Dragon-L | 6S LiPo 3300 mAh | 1,494 g | 301 W | 11.7 min | 9.9 min | 3.7; 2.8 / 2.8 | 22.2 / 22.1 m/s |

- **Hover time** is a full pack down to 20 % left in still air. **Filming time**
  is what a flight gives: until the low-battery return starts at 25 % left,
  less one minute for take-off and the way back.
- **Steady wind held** is where the first limit is reached: the lean limit
  (35 degrees on S, 25 on its Li-ion pack, 55 on L) or the thrust the pack can
  hold. These are
  airspeeds: following someone at 4 m/s into an 8 m/s wind is 12 m/s. Gusty
  air takes 3 to 5 m/s off (`sim/README.md`).
- **Both drones' masses are those of their CAD models** (`hardware/cad/README.md`,
  section 2a) plus 17 g for the wires that are not drawn. Dragon-L came out
  43 g over its plan, and its drag area half as large again, which costs
  about half a minute and 1 m/s of wind. Dragon-S came out about 100 g over
  the plan, which had no scanner. That is why its Li-ion pack, the plan's main
  pack, became the pack for calm days: it holds 1.5 times the drone's weight
  mid pack and 1.4 near its end, and the limit of 35 A that protects its cells
  is what holds it back.
- Dragon-L's LiPo packs may give 60 A (`MOT_BAT_CURR_MAX`): that is their
  XT60 plug's rating, not the cells' limit, and it costs 1 m/s of steady wind.

**Rated wind** (what the app allows: mean wind at the drone, with gusts on
top). It is 1 m/s below the highest mean wind that the simulator held in
turbulence and in gusts with 20 % of the pack left (`sim/README.md`):

| | Li-ion pack | LiPo pack |
|---|---|---|
| Dragon-S | 5 m/s, gusts to 7 | 7 m/s, gusts to 10 |
| Dragon-L | 10 m/s, gusts to 14 | 13 m/s, gusts to 17 |

The numbers are in `sim/results/ratings.json`, which the simulator's report
writes; the battery reserve and the app read them from there.

Filming time at the rated wind: Dragon-S 6.8 min (Li-ion, 5 m/s) or 3.7 min
(LiPo, 7 m/s); Dragon-L 13.0 min (Li-ion, 10 m/s) or 4.9 min (LiPo 2200,
13 m/s). Strong wind is what the LiPo packs are for, and it costs flight time.
The battery reserve for the way home costs more on top: it is sized for a
return against the rated wind (`ardupilot/tools/reserve.py`), with the battery
current that this model gives there (`results/lean_vs_airspeed.json`).

**Cold.** At 0 C a Li-ion pack's resistance about doubles. Dragon-S then has
thrust/weight 1.2 and cannot hold a hover at the end of the pack (0.9);
Dragon-L has 1.5, and 1.2 near the end of the pack, with nothing to spare
for wind. Li-ion packs must be at 15 C or warmer at take-off (carry
them in an inside pocket); below about 10 C fly the LiPo packs. At 0 C
Dragon-S's LiPo pack still holds 2.0 times the weight, and 1.9 near its end.

**Thin and hot air** (Li-ion, 20 % left):

| | Dragon-S hover, thrust/weight held, wind | Dragon-L hover, thrust/weight held, wind |
|---|---|---|
| Sea level, 15 C | 247 W, 1.41, 8.3 m/s | 276 W, 1.95, 16.0 m/s |
| Sea level, 35 C | 255 W, 1.37, 7.3 m/s | 285 W, 1.9, 16.2 m/s |
| 1,000 m, standard day | 259 W, 1.36, 6.7 m/s | |
| 1,500 m (Denver), standard day | 265 W, 1.33, 3.8 m/s | 296 W, 1.85, 16.4 m/s |
| 2,000 m, 30 C | 285 W, 1.26, none | 318 W, 1.75, 16.6 m/s |
| 3,000 m, 25 C | 301 W, 1.21, none | 335 W, 1.7, 16.7 m/s |
| 4,300 m (Colorado summit), standard day | 305 W, 1.2, none | 340 W, 1.7, 16.7 m/s |

"None": the hover alone takes more than three quarters of the thrust that the
pack can hold. **Dragon-S's Li-ion pack is for places below about 1,000 m.**
A hot day counts like height: 35 C at 600 m is air as thin as at 1,500 m on a
standard day. Its LiPo pack holds more than twice the drone's weight up to
4,000 m and leans to its limit before the thrust runs out (12 m/s or more,
steady).

![Dragon-L in wind](results/dragon_l_wind.png)
![Dragon-S in wind](results/dragon_s_wind.png)

## How sure are these numbers

Nothing has been built. The table below shows how far the Li-ion results move
when an uncertain input is wrong (steady wind held with 20 % left).

| Input changed | Dragon-S | Dragon-L |
|---|---|---|
| As designed | 8.4 min, 8.3 m/s | 16.9 min, 16.0 m/s |
| Airframe 10 % heavier | 8.0 min, 6.1 m/s | 16.2 min, 15.8 m/s |
| Body drag 25 % higher | 8.4 min, 7.8 m/s | 16.9 min, 15.4 m/s |
| Rotor drag 50 % higher | 8.4 min, 8.4 m/s | 16.9 min, 15.4 m/s |
| Hover power 15 % higher | 7.3 min, none | 14.8 min, 14.0 m/s |
| With the ring of seven short-range sensors (10 g) | 8.3 min, 7.8 m/s | 16.8 min, 16.0 m/s |

**Dragon-S's Li-ion pack stands or falls with the hover power.** If the real
drone takes 15 % more than the model's 247 W, this pack has no thrust to spare
near its end, even at sea level. So the first flights are flown on the LiPo
pack, and the hover current they show decides whether the Li-ion pack is worth
using. Model: 16.9 A on a half-used LiPo pack, 18.7 A on Li-ion. At 19 A or
more on LiPo (21 A on Li-ion) it is not (`docs/flight-test-plan.md`, stage 2).

- **Dragon-S hover power is the least certain number: 205 to 285 W, so 7 to
  10 min on Li-ion and 4.5 to 6 min on LiPo, down to 20 % left.** The curve comes from a different motor of the same size on a
  ducted test frame; the only part-load test of the chosen motor with a
  3.5-inch prop reads 20 % higher. Test one motor and prop on a scale before
  buying four.
- **Dragon-L hover power: plus or minus 15 %.** Its curve is a manufacturer
  table for a 7.5-inch 3-blade prop scaled to 7 inches. One outside check: a
  published 7-inch long-range flight implies 390 to 440 W in cruise; the model
  gives 413 W.
- **Rotor in-plane drag** (`k_momentum` 0.25 open props, 0.55 ring guards) is the
  largest unknown for the lean angle. Measurements on guarded rotors give 1.8 to
  2.5 times the drag of an open rotor, hence 0.45 to 0.63. ArduPilot can
  identify it from the first flight logs.
- **Airframe drag areas** are frontal area times a drag coefficient of about 1
  (S: 0.0142 m2 head-on and 0.0251 m2 from above; L: 0.0163 and 0.0245 m2;
  the CAD models' silhouettes without phone and cradle), not CFD or a tunnel. The phone is a flat
  plate, face to the wind: 0.0126 m2 with a coefficient of 1.17. Edge-on to the
  wind it costs almost nothing, which the shot planner uses.
- **Power in wind** uses a first-order model of how much faster a fixed-pitch
  prop must spin when air blows through the tilted disc; expect 20 to 30 %
  error on flight times in strong wind.
- **Masses** are the CAD models', until the parts are weighed; bought frames have come out 60 g over their listing.
- **Li-ion cells**: the 18650 pack's 45 A label has no independent test, so the
  autopilot limit is set to 35 A, which any good high-drain 18650 delivers.
- **Motor heat on Dragon-S**: each 18 g motor turns about 19 W into heat at
  hover and 25 to 30 W at the wind limit, an estimated 40 to 60 C and 60 to
  95 C above the air. Hover is fine; long holds in strong wind on a hot day
  are marginal. Neither motor has a published continuous rating.
- **Pack heat on Dragon-S**: the Li-ion pack turns about 23 W into heat at
  hover (18.7 A through 65 milliohm) and the LiPo pack about 5 W. Without any
  cooling the Li-ion pack would end a flight 50 to 60 C warmer than it began;
  how much the air takes away is not modelled. Measure it after the first
  flights, let a warm pack cool before charging, and keep the Li-ion pack for
  mild days (`docs/flight-test-plan.md`).

An independent review of this model (thrust limits, battery limiter, masses,
cold packs) led to the present numbers; earlier figures were higher because
they let the pack sag below what the cells and the autopilot allow.

Sources for every bench point and part mass: `docs/research/propulsion-parts.md`.
