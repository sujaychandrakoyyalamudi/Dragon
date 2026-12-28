#!/usr/bin/env python3
"""How much does the maximum holdable wind depend on what we do not know, or could change?

Repeats the wind-hold test of run_wind_hold.py with one thing changed at a time and searches,
in 1 m/s steps, for the strongest mean wind that is still held in each condition. The variants
named "airframe" change the simulated vehicle but not the autopilot parameters, as when a spec
value turns out to be wrong.

Writes results/<vehicle>/sensitivity.csv and .json.

    python run_sensitivity.py dragon_s dragon_l
"""
from __future__ import annotations

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor

import vehicle_model as vm
from run_wind_hold import CONDITIONS, RESULTS, Case, try_fly

SEEDS = 3


def rate_gains_times(v: vm.Vehicle, factor: float) -> tuple:
    gains = vm.rate_gains(v)
    return tuple((f"ATC_RAT_{ax}_{k}", gains[ax][k] * factor) for ax in ("RLL", "PIT") for k in "PID")


def variants(v: vm.Vehicle) -> dict[str, dict]:
    no_battery_failsafe = (("BATT_FS_LOW_ACT", 0.0), ("BATT_FS_CRT_ACT", 0.0))
    return {
        "baseline": {},
        "lean limit 30 deg (ArduCopter default)": {"params": (("ATC_ANGLE_MAX", 30.0),)},
        "lean limit 60 deg": {"params": (("ATC_ANGLE_MAX", 60.0),)},
        "airframe: drag +50%": {"plant": (("cda", 1.5), ("mdrag", 1.5))},
        "airframe: max thrust -20%": {"plant": (("max_thrust", 0.8),)},
        "airframe: mass +15%": {"plant": (("mass", 1.15), ("hover_power", 1.15 ** 1.5))},
        "airframe: inertia +50%": {"plant": (("inertia", 1.5),)},
        "airframe: motors half as quick": {"plant": (("motor_tau", 2.0),)},
        "wind from 45 deg off the nose": {"wind_from": 45.0},
        "wind from the side": {"wind_from": 90.0},
        "battery at 45% when the test starts": {"soc": 0.45, "params": no_battery_failsafe},
        "field at 3000 m elevation": {"home_alt": 3000.0},
        "turbulence 0.30 instead of 0.18": {"turbulence": 0.30},
        "LOITER instead of GUIDED": {"mode": "loiter"},
        "rate gains halved": {"params": rate_gains_times(v, 0.5)},
        "rate gains doubled": {"params": rate_gains_times(v, 2.0)},
        "model: SITL's instant motors": {"motor_lag": False},
        "model: electrical power in rotor formula": {"literal_power": True},
    }


def search(job: tuple[str, str, str]) -> dict:
    """Bisect for the last whole m/s that is held (baseline sweeps show that holding is monotonic in wind)."""
    vehicle, label, condition = job
    v = vm.load_vehicle(vehicle)
    options = variants(v)[label]
    tag = "sens-" + "".join(ch if ch.isalnum() else "_" for ch in label)[:40]

    def fails(wind: int) -> str:
        for seed in range(1, (SEEDS if condition == "turbulent" else 1) + 1):
            r = try_fly(Case(vehicle, float(wind), condition, seed=seed, tag=tag, **options))
            if not r["held"]:
                return " / ".join(x for x in (r["limited_by"], r["lost"]) if x) or "position error"
        return ""

    lo, hi, reason = 0, int(v.wind_sweep_max) + 10, "not reached"
    while hi - lo > 1:
        mid = (lo + hi) // 2
        why = fails(mid)
        if why:
            hi, reason = mid, why
        else:
            lo = mid
    return {"vehicle": vehicle, "variant": label, "condition": condition, "max_wind_held_ms": lo, "what_fails_next": reason}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicles", nargs="+")
    ap.add_argument("--only", nargs="+", help="run only variants whose name contains one of these words")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    for name in args.vehicles:
        labels = [x for x in variants(vm.load_vehicle(name)) if not args.only or any(w in x for w in args.only)]
        with ProcessPoolExecutor(args.jobs) as pool:
            found = list(pool.map(search, [(name, label, c) for label in labels for c in CONDITIONS]))
        rows = []
        for label in labels:
            r = {x["condition"]: x for x in found if x["variant"] == label}
            rows.append({"variant": label, **{f"{c}_ms": r[c]["max_wind_held_ms"] for c in CONDITIONS},
                         **{f"{c}_fails_next": r[c]["what_fails_next"] for c in CONDITIONS}})
            print(f"{name} {label:42} " + "  ".join(f"{c} {r[c]['max_wind_held_ms']:2d}" for c in CONDITIONS)
                  + f"   {r['steady']['what_fails_next']} | {r['turbulent']['what_fails_next']} | {r['gusts']['what_fails_next']}", flush=True)
        if not args.only:
            out = RESULTS / name
            out.mkdir(parents=True, exist_ok=True)
            (out / "sensitivity.json").write_text(json.dumps(rows, indent=1) + "\n")
            with open(out / "sensitivity.csv", "w", newline="") as f:
                w = csv.DictWriter(f, rows[0])
                w.writeheader()
                w.writerows(rows)


if __name__ == "__main__":
    main()
