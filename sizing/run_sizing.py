#!/usr/bin/env python3
"""Evaluate both drones with every battery option and write the results report.

    python sizing/run_sizing.py            # prints tables, writes sizing/results/*
"""

from __future__ import annotations

import json
import math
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

OUT = HERE / "results"
# (altitude m, degrees warmer than the standard atmosphere, label)
AIR = (
    (0, 0, "sea level, 15 C"),
    (0, 20, "sea level, 35 C"),
    (1500, 0, "1,500 m (Denver), standard day"),
    (2000, 28, "2,000 m, 30 C"),
    (3000, 0, "3,000 m, standard day (-4.5 C)"),
    (3000, 29.5, "3,000 m, 25 C"),
    (4300, 0, "4,300 m (Colorado summit), standard day"),
)
WINDS = {"dragon_s": (0, 3, 5, 8, 10, 12), "dragon_l": (0, 5, 8, 12, 15, 20)}


def battery_from(d: dict) -> Battery:
    return Battery(
        name=d["name"], chemistry=d["chemistry"], cells=d["cells"], capacity_ah=d["capacity_mah"] / 1000,
        mass_kg=(d["mass_g"] + d.get("airframe_extra_g", 0)) / 1000, resistance_ohm=d["resistance_mohm"] / 1000,
        max_continuous_a=d["max_continuous_a"], usable_fraction=d["usable_fraction"],
        nominal_cell_v=d.get("nominal_cell_v", 3.7), autopilot_current_a=d.get("autopilot_current_a"),
        limiter_cell_v=d.get("limiter_cell_v"),
    )


def with_pack(base, opt: dict):
    """The drone on this pack, with the pack's own lean limit where it has one."""
    return replace(base, battery=battery_from(opt), tilt_limit_deg=opt.get("tilt_deg", base.tilt_limit_deg))


def end_of_pack(v):
    return replace(v, battery=v.battery.end_of_pack())


def cold(v):
    return replace(v, battery=v.battery.cold())


def headline(v, rho: float | None = None) -> dict:
    """The numbers that matter for one configuration, mid pack and with 20 % left."""
    rho = air_density(0) if rho is None else rho
    e = end_of_pack(v)
    h, he = hover(v, rho), hover(e, rho)
    mw, mwe = max_wind(v, rho), max_wind(e, rho)
    return {
        "auw_g": round(v.mass_kg * 1000),
        "hover_w": round(h.power_w),
        "hover_a": round(h.current_a, 1),
        "hover_min": round(h.endurance_min, 1),
        "filming_min": round(h.filming_min, 1),
        "tw_burst": round(h.thrust_to_weight, 2),
        "tw_sustained": round(h.thrust_to_weight_continuous, 2),
        "tw_sustained_end": round(he.thrust_to_weight_continuous, 2),
        "cap_a": round(v.battery.current_cap_a, 1),
        "cap_end_a": round(e.battery.current_cap_a, 1),
        "burst_cell_v": round(h.full_throttle.voltage / v.battery.cells, 2),
        "max_wind_ms": round(mw["hold"], 1),
        "max_wind_limit": mw["limited_by"],
        "max_wind_end_ms": round(mwe["hold"], 1),
        "max_wind_end_limit": mwe["limited_by"],
    }


def evaluate(key: str) -> dict:
    base = load_vehicle(key)
    options = yaml.safe_load((HERE / "options.yaml").read_text())[key]
    rows = []
    for opt in options:
        v = with_pack(base, opt)
        h = hover(v)
        row = {"battery": v.battery.name, "energy_wh": round(v.battery.energy_wh, 1),
               "g_per_w": round(h.grams_per_watt, 2), **headline(v)}
        row["wind"] = [
            {"wind_ms": t.wind, "tilt_deg": round(t.tilt_deg, 1), "power_w": round(t.power_w),
             "current_a": round(t.current_a, 1), "thrust_pct": round(100 * t.thrust_fraction),
             "minutes": round(t.endurance_min, 1),
             "filming_min": round(max(0.0, v.battery.energy_wh * 0.75 / t.power_w * 60 - 1.0), 1), "ok": t.feasible}
            for t in wind_sweep(v, WINDS[key])
        ]
        row["altitude"] = []
        for alt, dt, label in AIR:
            rho = air_density(alt, dt)
            hl = headline(v, rho)
            row["altitude"].append({"where": label, "alt_m": alt, "rho": round(rho, 3), **{k: hl[k] for k in (
                "hover_w", "hover_min", "tw_burst", "tw_sustained_end", "max_wind_ms", "max_wind_end_ms")}})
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
    heavier = replace(base, fixed_masses_kg={k: m * 1.1 for k, m in base.fixed_masses_kg.items()})
    draggier = replace(base, cda_x=base.cda_x * 1.25, cda_z=base.cda_z * 1.25)
    ring = dict(base.fixed_masses_kg)           # the option: seven short-range sensors with their screws and cables
    ring["obstacle_sensors"] = 0.0102
    option_case = ("with the ring of short-range sensors (+10 g)", replace(base, fixed_masses_kg=ring))
    cases = [
        ("baseline", base),
        option_case,
        ("airframe mass +10 %", heavier),
        ("body drag +25 %", draggier),
        ("rotor drag +50 %", replace(base, k_momentum=base.k_momentum * 1.5)),
        ("hover power +15 %", replace(base, unit=replace(base.unit, guard_power_factor=base.unit.guard_power_factor * 1.15))),
        ("peak thrust -15 %", replace(base, unit=replace(base.unit, guard_max_thrust_factor=base.unit.guard_max_thrust_factor * 0.85))),
        ("pack at 0 C", cold(base)),
        ("mass +10 %, body drag +25 % together", replace(heavier, cda_x=draggier.cda_x, cda_z=draggier.cda_z)),
    ]
    return [{"case": label, **headline(v)} for label, v in cases]


def lean_tables() -> dict:
    """Lean angle needed to stand still against a head wind, per drone and pack.

    The app turns this round: from the lean (less the part that is acceleration) it reads the
    airspeed, and airspeed minus ground speed is the wind.

    The battery current at each airspeed with 20 % of the pack left is what the way home costs:
    ardupilot/tools/reserve.py sizes the battery reserve with it.
    """
    out = {"note": "tilt_deg needed to hold position at airspeed_ms, sea level, phone face-on to the wind; "
                   "amps_end_of_pack is the battery current there with 20 % of the charge left; "
                   "hover_min is a hover in still air from a full pack down to 20 % left"}
    for key in ("dragon_s", "dragon_l"):
        base = load_vehicle(key)
        options = yaml.safe_load((HERE / "options.yaml").read_text())[key]
        for opt in options:
            if "pack" not in opt:                   # compared here, but not a pack the drones are flown with
                continue
            pack = opt["pack"]
            v = with_pack(base, opt)
            rows, amps, low = [], [], end_of_pack(v)
            for w in range(0, 31):
                t = wind_sweep(v, [w])[0]
                if t.tilt_deg > v.tilt_limit_deg + 5:
                    break
                rows.append([w, round(t.tilt_deg, 1)])
                a = wind_sweep(low, [w])[0].current_a
                if math.isfinite(a):            # beyond that the pack cannot hold the drone in this wind
                    amps.append([w, round(a, 1)])
            out[f"{key}_{pack}"] = {"mass_g": round(v.mass_kg * 1000), "tilt_limit_deg": v.tilt_limit_deg,
                                    "hover_min": round(hover(v).endurance_min, 2),
                                    "airspeed_ms__tilt_deg": rows, "airspeed_ms__amps_end_of_pack": amps}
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
    (OUT / "lean_vs_airspeed.json").write_text(json.dumps(lean_tables(), indent=1))
    for k, r in report.items():
        print(f"\n## {r['name']}: airframe {r['dry_mass_g']} g + phone {r['phone_g']} g + battery")
        print("| battery | take-off g | hover W | hover min | filming min | T/W burst | T/W held, mid / 20 % left | wind held m/s, mid / 20 % left |")
        print("|---|--:|--:|--:|--:|--:|--:|--:|")
        for o in r["options"]:
            print(f"| {o['battery']} | {o['auw_g']} | {o['hover_w']} | {o['hover_min']} | {o['filming_min']} | {o['tw_burst']} | "
                  f"{o['tw_sustained']} / {o['tw_sustained_end']} | {o['max_wind_ms']} ({o['max_wind_limit']}) / {o['max_wind_end_ms']} ({o['max_wind_end_limit']}) |")
        o = r["options"][0]
        print(f"\nlimiter, default battery: {o['cap_a']} A mid pack, {o['cap_end_a']} A with 20 % left; burst pulls the cells to {o['burst_cell_v']} V")
        print("wind, default battery: " + "; ".join(
            f"{w['wind_ms']:.0f} m/s: {w['tilt_deg']} deg, {w['power_w']} W, {w['current_a']} A, filming {w['filming_min']} min{'' if w['ok'] else ' (beyond limit)'}" for w in o["wind"]))
        print("air, default battery:")
        for a in o["altitude"]:
            print(f"  {a['where']}: hover {a['hover_w']} W, {a['hover_min']} min, T/W burst {a['tw_burst']}, held at 20 % left {a['tw_sustained_end']}, wind {a['max_wind_ms']} / {a['max_wind_end_ms']}")
        print("sensitivity (default battery):")
        for c in r["sensitivity"]:
            print(f"  {c['case']}: {c['auw_g']} g, hover {c['hover_w']} W, {c['hover_min']} min, T/W {c['tw_burst']} burst, {c['tw_sustained']} / {c['tw_sustained_end']} held, "
                  f"wind {c['max_wind_ms']} ({c['max_wind_limit']}) / {c['max_wind_end_ms']} ({c['max_wind_end_limit']})")


if __name__ == "__main__":
    main()
