#!/usr/bin/env python3
"""Draw the figures for results/<vehicle>/ from finished runs.

    wind_hold.png      error, tilt, motor command and endurance against wind speed
    gust_response.png  the gust run at the target wind, over time (needs its telemetry in runs/)

    python plot_results.py dragon_s dragon_l
"""
from __future__ import annotations

import argparse
import csv
import json
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

import vehicle_model as vm  # noqa: E402
from run_wind_hold import CONDITIONS, HOLD_MAX_M, RESULTS, Case  # noqa: E402

COLOR = dict(zip(CONDITIONS, ("#257de0", "#f47230", "#00b894")))
MARKER = dict(zip(CONDITIONS, ("o", "s", "^")))
INK, INK2, GRID, CONTEXT = "#191919", "#666666", "#e4e4e4", "#a8a8a8"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "text.color": INK, "axes.labelcolor": INK2,
    "axes.edgecolor": GRID, "axes.linewidth": 1, "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False,
    "xtick.color": INK2, "ytick.color": INK2, "xtick.major.size": 0, "ytick.major.size": 0,
    "axes.titlesize": 10, "axes.titlelocation": "left", "axes.titleweight": "bold", "axes.titlepad": 10,
    "lines.linewidth": 2, "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round",
})


def reference(ax, value: float, label: str, right: bool = False) -> None:
    """Dashed line with its name above it at the left end, or below it at the right end."""
    ax.axhline(value, color=INK2, lw=1.5, ls=(0, (4, 2.7)), zorder=1.5)
    ax.annotate(label, (float(right), value), xycoords=("axes fraction", "data"), xytext=(-4, -4) if right else (4, 4),
                textcoords="offset points", ha="right" if right else "left", va="top" if right else "bottom",
                color=INK2, fontsize=8)


def wind_hold(vehicle: str, tag: str = "") -> None:
    v = vm.load_vehicle(vehicle)
    stem = f"wind_hold{'-' + tag if tag else ''}"
    data = json.loads((RESULTS / vehicle / f"{stem}.json").read_text())
    conditions = [c for c in CONDITIONS if c in data["summary"]]

    def series(condition, key, pick=max):
        """One point per wind speed; the worst of the turbulence seeds."""
        runs = [r for r in data["runs"] if r["condition"] == condition]
        winds = sorted({r["wind"] for r in runs})
        return winds, [pick(r[key] for r in runs if r["wind"] == w) for w in winds], [
            all(r["held"] for r in runs if r["wind"] == w) for w in winds]

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 8.2), sharex=True)
    panels = ((axes[0, 0], "pos_error_max_m", 1, "Largest position error [m], log scale"),
              (axes[0, 1], "tilt_max_deg", 1, "Largest tilt [deg]"),
              (axes[1, 0], "motor_max", 100, "Highest command of any motor [% of full]"))
    for ax, key, scale, title in panels:
        for c in conditions:
            x, y, held = series(c, key)
            y = [scale * a for a in y]
            ax.plot(x, y, color=COLOR[c], zorder=2)
            for a, b, ok in zip(x, y, held):
                ax.plot(a, b, MARKER[c], ms=8.5, mfc=COLOR[c] if ok else "white", mec="white" if ok else COLOR[c],
                        mew=1.5, zorder=3)
        ax.set_title(title)
    ax = axes[0, 0]
    ax.set_yscale("log")
    ax.set_ylim(0.03, 60)
    ax.set_yticks([0.1, 1, 10], ["0.1", "1", "10"])
    ax.minorticks_off()
    reference(ax, HOLD_MAX_M, f"hold limit {HOLD_MAX_M:g} m")
    axes[0, 1].set_ylim(0, 60)
    reference(axes[0, 1], v.angle_max, f"commanded lean limit {v.angle_max:g} deg")
    axes[1, 0].set_ylim(0, 112)
    reference(axes[1, 0], 100, "full command 100%")

    ax, base = axes[1, 1], conditions[0]
    good = sorted((r for r in data["runs"] if r["condition"] == base and r["held"]), key=lambda r: r["wind"])
    for key, color, label in (("endurance_sitl_min", CONTEXT, "SITL battery model"),
                              ("endurance_est_min", COLOR["steady"], "rotor-theory estimate")):
        ax.plot([r["wind"] for r in good], [r[key] for r in good], color=color, zorder=2, label=label)
        if good:
            ax.plot(good[-1]["wind"], good[-1][key], "o", ms=8.5, mfc=color, mec="white", mew=1.5, zorder=3)
            ax.annotate(f"{good[-1][key]:.1f}", (good[-1]["wind"], good[-1][key]), xytext=(8, 0),
                        textcoords="offset points", va="center", fontsize=8)
    ax.set_ylim(0, 1.2 * max([r["endurance_est_min"] for r in good] or [1]))
    ax.legend(loc="lower left", frameon=False, fontsize=8, labelcolor=INK2)
    ax.set_title(f"Endurance in {base} wind [min], {100 * v.usable_fraction:.0f}% of the battery")
    for ax in axes.flat:
        ax.axvline(v.wind_target, color=INK2, lw=1.5, ls=(0, (4, 2.7)), zorder=1.5)
        ax.set_xlim(-0.6, max(r["wind"] for r in data["runs"]) + 0.6)
    axes[0, 0].annotate(f"target {v.wind_target:g} m/s", (v.wind_target, 0.0), xycoords=("data", "axes fraction"),
                        xytext=(4, 5), textcoords="offset points", color=INK2, fontsize=8)
    for ax in axes[1]:
        ax.set_xlabel("mean wind speed [m/s]")

    s = data["summary"]
    seeds = len({r["seed"] for r in data["runs"]})
    names = {"steady": "steady wind", "turbulent": f"turbulence, worst of {seeds}", "gusts": f"gusts to {v.wind_gust / v.wind_target:.2g} x mean"}
    handles = [Line2D([], [], color=COLOR[c], marker=MARKER[c], ms=8.5, mec="white", mew=1.5, label=names[c]) for c in conditions]
    handles.append(Line2D([], [], color="none", marker="o", ms=8.5, mfc="white", mec=INK2, mew=1.5, label="hollow: position not held"))
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.045, 0.932), ncols=4, frameon=False, fontsize=9)
    held = {c: "no" if s[c]["max_wind_held_ms"] is None else f"{s[c]['max_wind_held_ms']:g} m/s" for c in conditions}
    kind = {"steady": "steady wind", "turbulent": "turbulent wind", "gusts": "gusty wind"}
    fig.suptitle(f"{v.title}: holds position in " + ", ".join(f"{held[c]} {kind[c]}" for c in conditions) + (f"  [{tag}]" if tag else ""),
        x=0.055, y=0.975, ha="left", fontsize=13, fontweight="bold")
    fig.subplots_adjust(left=0.06, right=0.975, top=0.85, bottom=0.07, hspace=0.24, wspace=0.14)
    fig.savefig(RESULTS / vehicle / f"{stem}.png", dpi=130)
    plt.close(fig)


def gust_response(vehicle: str) -> None:
    v = vm.load_vehicle(vehicle)
    path = Case(vehicle, v.wind_target, "gusts").run_dir / "telemetry.csv"
    if not path.exists():
        print(f"{path} is missing, gust_response.png not drawn; run run_wind_hold.py first")
        return
    with open(path) as f:
        rows = list(csv.DictReader(f))
    still = [r for r in rows if r["phase"] == "still air"][-80:]
    n0, e0 = (sum(float(r[k]) for r in still) / len(still) for k in ("t_n", "t_e"))
    hold = [{k: float(x) for k, x in r.items() if k != "phase"} for r in rows if r["phase"] == "hold"]
    t = [r["t"] - hold[0]["t"] for r in hold]
    panels = (
        ("Wind speed at the drone [m/s]", [math.hypot(r["wind_n"], r["wind_e"]) for r in hold], None),
        ("Distance from the hover point [m]", [math.hypot(r["t_n"] - n0, r["t_e"] - e0) for r in hold], (HOLD_MAX_M, f"hold limit {HOLD_MAX_M:g} m")),
        ("Tilt [deg]", [math.degrees(math.acos(math.cos(math.radians(r["t_roll_deg"])) * math.cos(math.radians(r["t_pitch_deg"]))))
                        for r in hold], (v.angle_max, f"lean limit {v.angle_max:g} deg")),
        ("Highest motor command [% of full]", [100 * max(r[f"m{i}"] for i in range(1, 5)) for r in hold], (100, "full command 100%")),
    )
    fig, axes = plt.subplots(4, 1, figsize=(9.5, 9), sharex=True)
    for ax, (title, y, ref) in zip(axes, panels):
        ax.plot(t, y, color=COLOR["steady"])
        ax.set_title(title)
        ax.set_ylim(0, 1.16 * max(max(y), ref[0] if ref else 0))
        if ref:
            reference(ax, *ref, right=True)
        i = max(range(len(y)), key=y.__getitem__)
        ax.plot(t[i], y[i], "o", ms=8.5, mfc=COLOR["steady"], mec="white", mew=1.5)
        ax.annotate(f"{y[i]:.3g}", (t[i], y[i]), xytext=(8, 0), textcoords="offset points", va="center", fontsize=8)
    axes[-1].set_xlabel("time [s]; three gusts along the wind (1.5, 3, 6 s), then two from the side (3, 1.5 s)")
    axes[-1].set_xlim(0, t[-1])
    fig.suptitle(f"{v.title}: gusts to {v.wind_gust:g} m/s on top of a steady {v.wind_target:g} m/s", x=0.06, y=0.98,
                 ha="left", fontsize=13, fontweight="bold")
    fig.subplots_adjust(left=0.07, right=0.975, top=0.91, bottom=0.06, hspace=0.42)
    fig.savefig(RESULTS / vehicle / "gust_response.png", dpi=130)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicles", nargs="+")
    ap.add_argument("--tag", default="", help="as given to run_wind_hold.py")
    args = ap.parse_args()
    for name in args.vehicles:
        wind_hold(name, args.tag)
        if not args.tag:
            gust_response(name)


if __name__ == "__main__":
    main()
