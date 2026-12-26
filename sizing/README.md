# Sizing model

Answers three questions for each drone: how much power to hover, how long it
flies, and how much wind it can hold position in.

```
python -m venv .venv && .venv/bin/pip install -r sizing/requirements.txt
.venv/bin/python -m pytest sizing/tests        # 17 physics and consistency checks
.venv/bin/python sizing/run_sizing.py          # tables + sizing/results/*.png, sizing.json
```

## How it works

| Piece | Method | File |
|---|---|---|
| Hover power | Interpolates measured thrust-stand points (thrust, electrical watts), so motor, ESC and prop losses are whatever the bench saw | `dragon_sizing/propulsion.py`, `bench/*.yaml` |
| Thin air | Same thrust in thinner air needs the same torque at higher speed: power scales with 1/sqrt(density). Full-throttle thrust scales with density^0.6 because a voltage-limited motor speeds up as the load falls | `propulsion.py`, `atmosphere.py` |
| Battery | Constant-power load on a pack with internal resistance; full-throttle thrust is solved together with the sag it causes; a separate figure respects the pack's continuous-current rating | `battery.py`, `performance.py` |
| Wind hold | Level-flight trim: thrust tilted into the wind balances weight, airframe drag (separate head-on and top-down drag areas), the phone as a flat plate held upright by its cradle, and rotor in-plane drag `k*sqrt(rho*A*T)*V` | `performance.py` |
| Power in wind | Glauert momentum theory for induced velocity in edgewise flow, plus work against drag and a profile-power term taken from the bench data that grows with rpm cubed (a fixed-pitch prop spins faster when the wind blows through the tilted disc) | `propulsion.py` |

Limits checked in wind: lean angle (autopilot limit), thrust used versus 75 % of
what is available in that airflow (the rest is kept for control), and battery
current.

## Results (iPhone 18 Pro, 211 g, the heaviest Pro)

| | Battery | Take-off mass | Hover | Hover time | Thrust/weight burst, sustained | Holds wind up to |
|---|---|--:|--:|--:|--:|--:|
| Dragon-S | 4S Li-ion 3000 mAh | 701 g | 193 W | 10.7 min | 2.3, 2.1 | 14.9 m/s |
| Dragon-S | 4S LiPo 1300 mAh | 656 g | 177 W | 5.2 min | 3.3, 3.2 | 14.4 m/s |
| Dragon-L | 6S Li-ion 4500 mAh | 1,260 g | 239 W | 19.5 min | 3.1, 2.4 | 21.4 m/s |
| Dragon-L | 6S LiPo 2200 mAh | 1,174 g | 218 W | 10.7 min | 4.8, 4.4 | 24.0 m/s |
| Dragon-L | 6S LiPo 3300 mAh | 1,360 g | 264 W | 13.3 min | 4.4, 3.9 | 25.9 m/s |

Wind figures are for a steady wind and say where the first limit is reached:
the lean-angle limit (40 degrees for S, 55 degrees for L) or, for Dragon-L on
the Li-ion pack, thrust use reaching 75 % of what the sagging pack can give.
Gusty air takes several m/s off: the flight simulator in `sim/` holds 10 to
11 m/s (S) and 17 to 19 m/s (L) in turbulence and gusts. Wind also costs flight
time: Dragon-S 10.1 min at 8 m/s, Dragon-L 11.6 min at 15 m/s. At 3,000 m
Dragon-L still hovers 16.9 min with thrust/weight 2.7; Dragon-S on Li-ion falls
to thrust/weight 2.0, so use the LiPo pack at altitude.

![Dragon-L in wind](results/dragon_l_wind.png)
![Dragon-S in wind](results/dragon_s_wind.png)

## What is still an estimate

- **Rotor in-plane drag** (`k_momentum` 0.25 open props, 0.40 ring guards) is the
  largest unknown. With it 50 % higher, the steady-wind limits drop to 20.8 m/s
  (L) and 12.9 m/s (S). ArduPilot can identify it from the first flight logs.
- **Power in wind** uses a first-order model of how much faster a fixed-pitch
  prop must spin when air blows through the tilted disc; expect 20 to 30 %
  error on the flight times in strong wind.
- **Airframe drag areas** come from frontal-area estimates, not CFD or a tunnel.
- **Dragon-S peak thrust**: no bench test exists for the EMAX 2004 with a 90 mm
  prop; the last curve point is scaled from a similar motor. Test one motor first.
- **Frame, legs, cradle and wiring masses** are estimates until parts are weighed.
- The Dragon-L curve is a manufacturer table scaled from 7.5 to 7.0 inch.

Sources for every bench point and part mass: `docs/research/propulsion-parts.md`.
