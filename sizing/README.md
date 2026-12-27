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
| Dragon-S | 4S LiPo 1800 mAh: its only pack | 841 g | 246 W | 5.2 min | 3.9 min | 2.6; 2.4 / 2.4 | 12.0 / 12.0 m/s |
| Dragon-S | *4S Li-ion 3000 mAh: dropped* | *844 g* | *247 W* | *8.4 min* | *6.9 min* | *1.9; 1.5 / 1.4* | *9.0 / 8.3 m/s* |
| Dragon-L | 6S Li-ion 4500 mAh: its standard pack | 1,393 g | 276 W | 16.9 min | 14.9 min | 2.5; 2.2 / 1.95 | 17.7 / 16.0 m/s |
| Dragon-L | 6S LiPo 2200 mAh: wind and cold | 1,308 g | 254 W | 9.2 min | 7.6 min | 3.7; 3.1 / 3.1 | 22.4 / 22.3 m/s |
| Dragon-L | 6S LiPo 3300 mAh | 1,494 g | 301 W | 11.7 min | 9.9 min | 3.7; 2.8 / 2.8 | 22.2 / 22.1 m/s |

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
  section 2a) plus 17 g for the wires that are not drawn. Dragon-L came out
  43 g over its plan, and its drag area half as large again, which costs
  about half a minute and 1 m/s of wind. Dragon-S came out about 100 g over
  the plan, which had no scanner. That is why its Li-ion pack, the plan's main
  pack, was dropped: it would hold 1.5 times the drone's weight mid pack and
  1.4 near its end, because the limit of 35 A that protects its cells holds
  it back, and its XT30 plug is rated for 15 A where the hover takes 19 A.
  `options.yaml` keeps it for the comparison.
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

Filming time at the rated wind: Dragon-S 3.7 min (7 m/s); Dragon-L 13.0 min
(Li-ion, 10 m/s) or 4.9 min (LiPo 2200, 13 m/s). Strong wind is what the LiPo packs are for, and it costs flight time.
The battery reserve for the way home costs more on top: it is sized for a
return against the rated wind (`ardupilot/tools/reserve.py`), with the battery
current that this model gives there (`results/lean_vs_airspeed.json`).

**Cold.** At 0 C a Li-ion pack's resistance about doubles. Dragon-L then has
thrust/weight 1.5, and 1.2 near the end of the pack, with nothing to spare
for wind. Its Li-ion pack must be at 15 C or warmer at take-off (carry it in
an inside pocket); below about 10 C fly its LiPo pack. Dragon-S's LiPo pack
still holds 2.0 times the weight at 0 C, and 1.9 near its end.

**Thin and hot air** (each drone on its standard pack, 20 % left):

| | Dragon-S hover, thrust/weight held, wind | Dragon-L hover, thrust/weight held, wind |
|---|---|---|
| Sea level, 15 C | 246 W, 2.4, 12.0 m/s | 276 W, 1.95, 16.0 m/s |
| Sea level, 35 C | 254 W, 2.3, 12.4 m/s | 285 W, 1.9, 16.2 m/s |
| 1,500 m (Denver), standard day | 264 W, 2.3, 12.9 m/s | 296 W, 1.85, 16.4 m/s |
| 2,000 m, 30 C | 284 W, 2.2, 13.9 m/s | 318 W, 1.75, 16.6 m/s |
| 3,000 m, 25 C | 299 W, 2.1, 14.6 m/s | 335 W, 1.7, 16.7 m/s |
| 4,300 m (Colorado summit), standard day | 304 W, 2.0, 14.9 m/s | 340 W, 1.7, 16.7 m/s |

Thin air costs power and thrust, and with them flying time: Dragon-S hovers
4.2 min instead of 5.2 at 4,300 m. The wind figure does not fall, because drag
falls with the density too. Dragon-S leans to its limit before its thrust runs
out at every height in the table. A hot day counts like height: 35 C at 600 m
is air as thin as at 1,500 m on a standard day.

![Dragon-L in wind](results/dragon_l_wind.png)
![Dragon-S in wind](results/dragon_s_wind.png)

## How sure are these numbers

Nothing has been built. The table below shows how far the results move when
an uncertain input is wrong: hover time, and the steady wind held with 20 %
left, each drone on its standard pack.

| Input changed | Dragon-S | Dragon-L |
|---|---|---|
| As designed | 5.2 min, 12.0 m/s | 16.9 min, 16.0 m/s |
| Airframe 10 % heavier | 4.9 min, 12.2 m/s | 16.2 min, 15.8 m/s |
| Body drag 25 % higher | 5.2 min, 11.5 m/s | 16.9 min, 15.4 m/s |
| Rotor drag 50 % higher | 5.2 min, 10.0 m/s | 16.9 min, 15.4 m/s |
| Hover power 15 % higher | 4.5 min, 12.0 m/s | 14.8 min, 14.0 m/s |
| With the ring of seven short-range sensors (10 g) | 5.1 min, 12.0 m/s | 16.8 min, 16.0 m/s |

Dragon-S leans to its limit before its thrust runs out, so its wind figure
moves with the drag and not with mass or power (a heavier drone even holds a
little more wind at the same lean). Its flying time is what mass and power
cost. Compare the hover current of the first flights with the model's 16.9 A
on a half-used pack (`docs/flight-test-plan.md`, stage 2).

- **Dragon-S hover power is the least certain number: 205 to 285 W, so 4.5 to
  6 min down to 20 % left.** The curve comes from a different motor of the same size on a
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
- **Li-ion cells**: the model takes the 45 A that the cells' maker states for
  Dragon-L's pack (Molicel P45B). The pack is also sold with other cells:
  check what arrives (`docs/research/propulsion-parts.md`).
- **Motor heat on Dragon-S**: each 18 g motor turns about 19 W into heat at
  hover and 25 to 30 W at the wind limit, an estimated 40 to 60 C and 60 to
  95 C above the air. Hover is fine; long holds in strong wind on a hot day
  are marginal. Neither motor has a published continuous rating.
- **Pack heat**: Dragon-L's Li-ion pack turns about 16 W into heat at hover
  (13.5 A through 90 milliohm), the LiPo packs 4 to 5 W. How much the air
  takes away is not modelled. Feel the packs after the first flights and let
  a warm pack cool before charging (`docs/flight-test-plan.md`).

An independent review of this model (thrust limits, battery limiter, masses,
cold packs) led to the present numbers; earlier figures were higher because
they let the pack sag below what the cells and the autopilot allow.

Sources for every bench point and part mass: `docs/research/propulsion-parts.md`.
