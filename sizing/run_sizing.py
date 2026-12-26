#!/usr/bin/env python3
"""Evaluate both drones with every battery option and write the results report.

    python sizing/run_sizing.py            # prints tables, writes sizing/results/*
"""

from __future__ import annotations

import json
import sys
from dataclasses import replace
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from dragon_sizing import air_density, hover, load_vehicle, max_wind, wind_sweep  # noqa: E402
from dragon_sizing.battery import Battery  # noqa: E402
from dragon_sizing.performance import full_throttle  # noqa: E402

OUT = HERE / "results"
ALTITUDES = (0, 1500, 3000, 4300)  # m: sea level, Denver, high Sierra/Rockies trail, Colorado 14er
WINDS = {"dragon_s": (0, 3, 5, 8, 10, 12), "dragon_l": (0, 5, 8, 12, 15, 20)}


def battery_from(d: dict) -> Battery:
    return Battery(
        name=d["name"], chemistry=d["chemistry"], cells=d["cells"], capacity_ah=d["capacity_mah"] / 1000,
        mass_kg=d["mass_g"] / 1000, resistance_ohm=d["resistance_mohm"] / 1000,
        max_continuous_a=d["max_continuous_a"], usable_fraction=d["usable_fraction"],
        nominal_cell_v=d.get("nominal_cell_v", 3.7),
    )


def evaluate(key: str) -> dict:
    base = load_vehicle(key)
    options = yaml.safe_load((HERE / "options.yaml").read_text())[key]
    rows = []
    for opt in options:
        v = replace(base, battery=battery_from(opt))
        h = hover(v)
        cont = full_throttle(v, current_limit_a=v.battery.max_continuous_a)
        mw = max_wind(v)
        row = {
            "battery": v.battery.name,
            "auw_g": round(v.mass_kg * 1000),
            "energy_wh": round(v.battery.energy_wh, 1),
            "hover_w": round(h.power_w),
            "hover_a": round(h.current_a, 1),
            "hover_min": round(h.endurance_min, 1),
            "g_per_w": round(h.grams_per_watt, 2),
            "tw_burst": round(h.thrust_to_weight, 2),
            "tw_sustained": round(cont.thrust_n / v.weight_n, 2),
            "max_wind_ms": round(mw["hold"], 1),
            "max_wind_limit": mw["limited_by"],
            "wind": [
                {"wind_ms": t.wind, "tilt_deg": round(t.tilt_deg, 1), "power_w": round(t.power_w),
                 "thrust_pct": round(100 * t.thrust_fraction), "minutes": round(t.endurance_min, 1), "ok": t.feasible}
                for t in wind_sweep(v, WINDS[key])
            ],
            "altitude": [],
        }
        for alt in ALTITUDES:
            rho = air_density(alt)
            ha = hover(v, rho)
            row["altitude"].append({
                "alt_m": alt, "hover_w": round(ha.power_w), "hover_min": round(ha.endurance_min, 1),
                "tw_burst": round(ha.thrust_to_weight, 2), "max_wind_ms": round(max_wind(v, rho)["hold"], 1),
            })
        rows.append(row)
    return {
        "name": base.name,
        "dry_mass_g": round(base.dry_mass_kg * 1000),
        "phone_g": round(base.phone.mass_kg * 1000),
        "mass_breakdown_g": {k: round(m * 1000, 1) for k, m in base.mass_breakdown_kg.items()},
        "options": rows,
    }


def sensitivity(key: str) -> list[dict]:
    """How the headline numbers move with the least certain inputs."""
    base = load_vehicle(key)
    cases = [
        ("baseline", base),
        ("rotor drag +50 %", replace(base, k_momentum=base.k_momentum * 1.5)),
        ("body drag +50 %", replace(base, cda_x=base.cda_x * 1.5, cda_z=base.cda_z * 1.5)),
        ("hover power +15 %", replace(base, unit=replace(base.unit, guard_power_factor=base.unit.guard_power_factor * 1.15))),
        ("peak thrust -15 %", replace(base, unit=replace(base.unit, guard_max_thrust_factor=base.unit.guard_max_thrust_factor * 0.85))),
        ("dry mass +10 %", replace(base, fixed_masses_kg={k: m * 1.1 for k, m in base.fixed_masses_kg.items()})),
    ]
    out = []
    for label, v in cases:
        h, mw = hover(v), max_wind(v)
        out.append({"case": label, "auw_g": round(v.mass_kg * 1000), "hover_w": round(h.power_w),
                    "hover_min": round(h.endurance_min, 1), "tw_burst": round(h.thrust_to_weight, 2),
                    "max_wind_ms": round(mw["hold"], 1), "limit": mw["limited_by"]})
    return out


def plot(key: str) -> None:
    v = load_vehicle(key)
    winds = np.linspace(0, 26 if key == "dragon_l" else 16, 60)
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8))
    for alt, color in zip((0, 3000), ("#1f6feb", "#d1242f")):
        sweep = wind_sweep(v, winds, air_density(alt))
        ok = np.array([t.feasible for t in sweep])
        for ax, vals, label in zip(
            axes,
            ([t.tilt_deg for t in sweep], [t.power_w for t in sweep], [100 * t.thrust_fraction for t in sweep]),
            ("lean angle (deg)", "electrical power (W)", "thrust used (% of available)"),
        ):
            vals = np.array(vals)
            ax.plot(winds[ok], vals[ok], color=color, label=f"{alt} m")
            ax.plot(winds[~ok], vals[~ok], color=color, ls=":")
            ax.set_xlabel("steady wind (m/s)")
            ax.set_ylabel(label)
            ax.grid(alpha=0.3)
    axes[2].set_ylim(0, 120)
    axes[0].legend(title="altitude (dotted = beyond limits)")
    fig.suptitle(f"{v.name}: holding position in wind ({v.battery.name})")
    fig.tight_layout()
    fig.savefig(OUT / f"{key}_wind.png", dpi=130)
    plt.close(fig)


def main() -> None:
    OUT.mkdir(exist_ok=True)
    report = {k: evaluate(k) for k in ("dragon_s", "dragon_l")}
    for k in report:
        report[k]["sensitivity"] = sensitivity(k)
        plot(k)
    (OUT / "sizing.json").write_text(json.dumps(report, indent=1))
    for k, r in report.items():
        print(f"\n## {r['name']}: dry {r['dry_mass_g']} g + phone {r['phone_g']} g")
        print("| battery | AUW g | Wh | hover W | hover min | g/W | T/W burst | T/W sustained | max wind m/s (limit) |")
        print("|---|--:|--:|--:|--:|--:|--:|--:|---|")
        for o in r["options"]:
            print(f"| {o['battery']} | {o['auw_g']} | {o['energy_wh']} | {o['hover_w']} | {o['hover_min']} | {o['g_per_w']} | {o['tw_burst']} | {o['tw_sustained']} | {o['max_wind_ms']} ({o['max_wind_limit']}) |")
        o = r["options"][0]
        print("\nwind hold, default battery: " + "; ".join(f"{w['wind_ms']:.0f} m/s: {w['tilt_deg']} deg, {w['power_w']} W, {w['minutes']} min{'' if w['ok'] else ' (beyond limit)'}" for w in o["wind"]))
        print("altitude, default battery: " + "; ".join(f"{a['alt_m']} m: {a['hover_w']} W, {a['hover_min']} min, T/W {a['tw_burst']}, wind {a['max_wind_ms']}" for a in o["altitude"]))
        print("sensitivity: " + "; ".join(f"{s['case']}: {s['hover_min']} min, T/W {s['tw_burst']}, wind {s['max_wind_ms']} ({s['limit']})" for s in r["sensitivity"]))


if __name__ == "__main__":
    main()
