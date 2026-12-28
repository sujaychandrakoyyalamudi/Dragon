#!/usr/bin/env python3
"""Bring the simulator's vehicle files in line with the sizing model.

    /home/user/venvs/sizing/bin/python sync_from_sizing.py      (the sizing model needs scipy)

1. vehicles/dragon_s.yaml and dragon_l.yaml: mass, hover power, drag and the static thrust on a
   full pack (with what guards take of it) follow sizing/. These describe the drone with all the
   thrust its motors can give on a full pack. They are what the tuning is computed from.
2. vehicles/<drone>_<pack>20.yaml are written from scratch: the same drone with thrust cut to
   what the battery and the autopilot's limiter let it HOLD with 20 % of the charge left, in the
   design wind. SITL charges a fixed number of amperes per newton, so it cannot find this limit
   by itself; the sizing model can (sizing/dragon_sizing/performance.py, available_thrust).

The drag area is fitted so that this rig's drag formula needs the same lean as the sizing
model's (body + phone as a flat plate + rotor drag). That makes the two models consistent; it
does not make one a check of the other.
"""
from __future__ import annotations

import math
import re
import sys
from dataclasses import replace
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "sizing"))

import vehicle_model as vm  # noqa: E402
from dragon_sizing import available_thrust, hover, load_vehicle, wind_trim  # noqa: E402
from dragon_sizing.battery import Battery  # noqa: E402

G = 9.80665
# design wind per drone and pack: mean, gust [m/s]. The pack-limited thrust is matched to the sizing model at this
# mean wind, and the sweeps report results at it. The wind the app allows ("rated", sizing/README.md) is set
# 1 m/s under what these sweeps hold, so it can be lower than the design wind.
RATED = {("dragon_s", "lipo"): (8, 12), ("dragon_l", "liion"): (11, 16), ("dragon_l", "lipo"): (15, 20)}
BASE_WIND = {"dragon_s": (8, 12, 18), "dragon_l": (15, 20, 28)}     # target, gust, top of the sweep


def battery_from(d: dict) -> Battery:
    return Battery(name=d["name"], chemistry=d["chemistry"], cells=d["cells"], capacity_ah=d["capacity_mah"] / 1000,
                   mass_kg=(d["mass_g"] + d.get("airframe_extra_g", 0)) / 1000, resistance_ohm=d["resistance_mohm"] / 1000,
                   max_continuous_a=d["max_continuous_a"], usable_fraction=d["usable_fraction"],
                   nominal_cell_v=d.get("nominal_cell_v", 3.7), autopilot_current_a=d.get("autopilot_current_a"),
                   limiter_cell_v=d.get("limiter_cell_v"))


def battery_lines(b: Battery) -> tuple[tuple[str, str], ...]:
    """The battery block of a vehicle file, from the sizing model's pack."""
    return (("chemistry", "LiPo" if b.chemistry == "lipo" else "LiIon"), ("cells", str(b.cells)),
            ("capacity_mah", str(round(b.capacity_ah * 1000))), ("resistance_ohm", f"{b.resistance_ohm:.3f}"),
            ("cell_nominal_v", f"{b.nominal_cell_v}"), ("cell_empty_v", f"{b.floor_v / b.cells:.1f}"),
            ("usable_fraction", f"{b.usable_fraction:.2f}"))


def sub(text: str, key: str, value: str) -> str:
    """Replace the value of `key:` in yaml text, keeping the comment behind it."""
    new, n = re.subn(rf"(?m)^(\s*{re.escape(key)}:\s*)(\S+)", lambda m: m.group(1) + value, text, count=1)
    if n != 1:
        raise KeyError(key)
    return new


def fit_cda(v: vm.Vehicle, sz, winds) -> tuple[float, float]:
    """Drag area for which the rig's formula leans like the sizing model; returns it and the worst error [deg]."""
    want = [wind_trim(sz, w).tilt_deg for w in winds]

    def worst(cda: float) -> float:
        return max(abs(vm.spec_trim(replace(v, cda=cda), w)["tilt_deg"] - t) for w, t in zip(winds, want))

    grid = [0.005 + 0.0001 * i for i in range(400)]
    best = min(grid, key=worst)
    return round(best, 4), worst(best)


def held_static_thrust(v: vm.Vehicle, wind: float, held_n: float) -> float:
    """Static thrust [N] to give the simulated drone so that it can reach `held_n` in this wind."""
    def available(total: float) -> float:
        trial = replace(v, max_thrust=total, max_thrust_v=v.v_full)
        return vm.SitlFrame(vm.frame_json(trial)).trim(wind)["max_thrust_n"]

    return vm.bisect(lambda t: available(t) - held_n, v.weight * 1.05, v.weight * 12)


def main() -> None:
    options = yaml.safe_load((HERE.parent / "sizing" / "options.yaml").read_text())
    for key in ("dragon_s", "dragon_l"):
        sz = load_vehicle(key)
        path = HERE / "vehicles" / f"{key}.yaml"
        text = path.read_text()
        base = vm.load_vehicle(key)
        target, gust, top = BASE_WIND[key]
        winds = list(range(4, int(wind_trim_limit(sz)) + 1))
        base = replace(base, mass=sz.mass_kg, mdrag=sz.k_momentum)
        cda, err = fit_cda(base, sz, winds)
        h = hover(sz)
        static_full = sz.rotor_count * sz.unit.max_thrust(voltage=base.max_thrust_v)      # guards' share taken off
        for k, val in (("mass_kg", f"{sz.mass_kg:.3f}"), ("hover_power_w", f"{h.power_w:.0f}"),
                       ("max_thrust_kgf", f"{static_full / G:.2f}"),
                       ("momentum_drag_coef", f"{sz.k_momentum:.2f}"), ("cda_m2", f"{cda:.4f}"),
                       *battery_lines(sz.battery),
                       ("target_ms", str(target)), ("gust_ms", str(gust)), ("sweep_max_ms", str(top))):
            text = sub(text, k, val)
        path.write_text(text)
        print(f"{key}: {sz.mass_kg:.3f} kg, hover {h.power_w:.0f} W, drag area {cda} m2 (lean within {err:.1f} deg of the sizing model, "
              f"{winds[0]}-{winds[-1]} m/s)")

        for opt in options[key]:
            if "pack" not in opt:               # compared in the sizing model, but not a pack the drone is flown with
                continue
            pack = opt["pack"]
            szp = replace(sz, battery=battery_from(opt), tilt_limit_deg=opt.get("tilt_deg", sz.tilt_limit_deg))
            end = replace(szp, battery=szp.battery.end_of_pack())
            mean, peak = RATED[key, pack]
            t = wind_trim(end, mean)
            tilt = math.radians(t.tilt_deg)
            held = available_thrust(end, mean * math.cos(tilt), mean * math.sin(tilt))
            # The simulated drone must carry this pack, not the vehicle file's: its resistance and its hover
            # power decide how far the voltage sags, and with that how much static thrust gives `held`.
            b = szp.battery
            as_written = dict(battery_lines(b))
            v = replace(vm.load_vehicle(key), mass=szp.mass_kg, hover_power=float(f"{hover(szp).power_w:.0f}"),
                        chemistry=as_written["chemistry"], cells=b.cells, capacity_ah=float(as_written["capacity_mah"]) / 1000,
                        resistance=float(as_written["resistance_ohm"]), cell_nominal=float(as_written["cell_nominal_v"]),
                        cell_empty=float(as_written["cell_empty_v"]), usable_fraction=float(as_written["usable_fraction"]))
            cda_p, _ = fit_cda(v, szp, winds)
            v = replace(v, cda=cda_p)
            static = held_static_thrust(v, mean, held)
            vt = text
            lipo = b.chemistry == "lipo"
            for k, val in (("name", f"{key}_{pack}20"),
                           ("title", f"{sz.name}, {'LiPo' if lipo else 'Li-ion'} pack with 20 % left"),
                           ("mass_kg", f"{szp.mass_kg:.3f}"), ("hover_power_w", f"{hover(szp).power_w:.0f}"),
                           ("max_thrust_kgf", f"{static / G:.2f}"), *battery_lines(b),
                           ("cda_m2", f"{cda_p:.4f}"), ("target_ms", str(mean)), ("gust_ms", str(peak))):
                vt = sub(vt, k, val)
            # A pack that cannot hold the drone's lean limit to the end of its charge has one of its own
            # (tilt_deg in sizing/options.yaml, ATC_ANGLE_MAX in the pack's parameter file).
            vt = sub(vt, "angle_max_deg", f"{szp.tilt_limit_deg:g}")
            # The comment behind the mass names the pack of the vehicle file: name this case's pack instead.
            label = f"{b.cells}S {'LiPo' if lipo else 'Li-ion'} {round(b.capacity_ah * 1000)} mAh"
            vt = re.sub(r"(?m)^(mass_kg:.*phone and the ).*?( pack)$", lambda m: m.group(1) + label + m.group(2), vt, count=1)
            head = (f"# GENERATED by sync_from_sizing.py - do not edit.\n"
                    f"# {sz.name} with the thrust that {b.name} can HOLD with 20 % of its charge left\n"
                    f"# in a {mean} m/s wind: {held:.1f} N = {held / szp.weight_n:.2f} x weight (sizing model, inside the\n"
                    f"# autopilot's battery limiter). max_thrust_kgf below is the static thrust that gives the\n"
                    f"# simulated drone exactly that much in that wind.\n")
            body = vt.split("\n")
            first = next(i for i, line in enumerate(body) if line.startswith("name:"))
            (HERE / "vehicles" / f"{key}_{pack}20.yaml").write_text(head + "\n".join(body[first:]))
            print(f"  {key}_{pack}20: {szp.mass_kg:.3f} kg, holds {held:.1f} N ({held / szp.weight_n:.2f} x weight) at {mean} m/s; "
                  f"static {static / G:.2f} kgf; design wind {mean} m/s, gusts {peak}")


def wind_trim_limit(sz) -> float:
    from dragon_sizing import max_wind
    return min(max_wind(sz)["tilt"], 24.0)


if __name__ == "__main__":
    main()
