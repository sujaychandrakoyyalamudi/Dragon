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
| Dragon-S | 4S Li-ion 3000 mAh | 742 g | 210 W | 9.9 min | 8.3 min | 2.1; 1.7 / 1.6 | 13.7 / 12.5 m/s |
| Dragon-S | 4S LiPo 1800 mAh | 739 g | 209 W | 6.1 min | 4.7 min | 3.0; 2.7 / 2.7 | 13.7 / 13.7 m/s |
| Dragon-L | 6S Li-ion 4500 mAh | 1,350 g | 265 W | 17.6 min | 15.5 min | 2.6; 2.2 / 2.0 | 19.0 / 17.3 m/s |
| Dragon-L | 6S LiPo 2200 mAh | 1,266 g | 244 W | 9.6 min | 8.0 min | 3.8; 3.8 / 3.5 | 25.0 / 25.0 m/s |
| Dragon-L | 6S LiPo 3300 mAh | 1,452 g | 290 W | 12.1 min | 10.3 min | 3.8; 3.6 / 3.5 | 26.7 / 26.7 m/s |

- **Hover time** is a full pack down to 20 % left in still air. **Filming time**
  is what a flight gives: until the low-battery return starts at 25 % left,
  less one minute for take-off and the way back.
- **Steady wind held** is where the first limit is reached: the lean limit
  (40 degrees on S, 55 on L) or the thrust the pack can hold. These are
  airspeeds: following someone at 4 m/s into an 8 m/s wind is 12 m/s. Gusty
  air takes 3 to 5 m/s off (`sim/README.md`).
- Dragon-L's mass includes the 46 g scanning LiDAR and its mount.

**Rated wind** (what the app allows: mean wind at the drone, with gusts on
top). It is 1 m/s below the highest mean wind that the simulator held in
turbulence and in gusts with 20 % of the pack left (`sim/README.md`):

| | Li-ion pack | LiPo pack |
|---|---|---|
| Dragon-S | 7 m/s, gusts to 10 | 8 m/s, gusts to 12 |
| Dragon-L | 11 m/s, gusts to 15 | 15 m/s, gusts to 20 |

Filming time at the rated wind: Dragon-S 7.9 min (Li-ion, 7 m/s) or 4.4 min
(LiPo, 8 m/s); Dragon-L 13.1 min (Li-ion, 11 m/s) or 4.4 min (LiPo 2200,
15 m/s). Strong wind is what the LiPo packs are for, and it costs flight time.

**Cold.** At 0 C a Li-ion pack's resistance about doubles. Dragon-S then has
thrust/weight 1.3 and cannot hold a hover at the end of the pack; Dragon-L has
1.6. Li-ion packs must be at 15 C or warmer at take-off (carry them in an
inside pocket); below about 10 C fly the LiPo packs, which keep thrust/weight
above 2 even at 0 C.

**Thin and hot air** (Li-ion, 20 % left):

| | Dragon-S hover, thrust/weight held, wind | Dragon-L hover, thrust/weight held, wind |
|---|---|---|
| Sea level, 15 C | 210 W, 1.6, 12.5 m/s | 265 W, 2.0, 17.3 m/s |
| Sea level, 35 C | 217 W, 1.6, 12.3 m/s | 274 W, 2.0, 17.4 m/s |
| 2,000 m, 30 C | 242 W, 1.4, 11.1 m/s | 305 W, 1.8, 18.0 m/s |
| 3,000 m, 25 C | 255 W, 1.4, 9.6 m/s | 322 W, 1.75, 18.1 m/s |

Above 2,000 m fly Dragon-S on its LiPo pack.

![Dragon-L in wind](results/dragon_l_wind.png)
![Dragon-S in wind](results/dragon_s_wind.png)

## How sure are these numbers

Nothing has been built. The table below shows how far the Li-ion results move
when an uncertain input is wrong (steady wind held with 20 % left).

| Input changed | Dragon-S | Dragon-L |
|---|---|---|
| As designed | 9.9 min, 12.5 m/s | 17.6 min, 17.3 m/s |
| Airframe 10 % heavier | 9.5 min, 12.0 m/s | 16.9 min, 17.0 m/s |
| Body drag 25 % higher | 9.9 min, 12.0 m/s | 17.6 min, 16.7 m/s |
| Rotor drag 50 % higher | 9.9 min, 11.5 m/s | 17.6 min, 16.6 m/s |
| Hover power 15 % higher | 8.6 min, 9.3 m/s | 15.4 min, 15.2 m/s |
| Scanning LiDAR added to S / removed from L | 9.0 min, 11.1 m/s | 18.6 min, 17.5 m/s |

- **Dragon-S hover power is the least certain number: 175 to 240 W, so 8.5 to
  11.5 min.** The curve comes from a different motor of the same size on a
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
  (S: 0.009 m2 head-on, L: 0.011 m2), not CFD or a tunnel. The phone is a flat
  plate, face to the wind: 0.0126 m2 with a coefficient of 1.17. Edge-on to the
  wind it costs almost nothing, which the shot planner uses.
- **Power in wind** uses a first-order model of how much faster a fixed-pitch
  prop must spin when air blows through the tilted disc; expect 20 to 30 %
  error on flight times in strong wind.
- **Masses** of frame, legs, cradle, cables and screws are estimates until the
  parts are weighed; bought frames have come out 60 g over their listing.
- **Li-ion cells**: the 18650 pack's 45 A label has no independent test, so the
  autopilot limit is set to 35 A, which any good high-drain 18650 delivers.
- **Motor heat on Dragon-S**: each 18 g motor turns about 16 W into heat at
  hover and 25 to 30 W at the wind limit, an estimated 35 to 50 C and 60 to
  95 C above the air. Hover is fine; long holds in wind above 12 m/s on a hot
  day are marginal. Neither motor has a published continuous rating.

An independent review of this model (thrust limits, battery limiter, masses,
cold packs) led to the present numbers; earlier figures were higher because
they let the pack sag below what the cells and the autopilot allow.

Sources for every bench point and part mass: `docs/research/propulsion-parts.md`.
