#!/usr/bin/env python3
"""Films a simulated person in calm air, in the strongest wind each drone is rated for, and in that wind with gusts, with the
app's real flight logic and the real ArduCopter code.

    swift build -c release --product dragon-sitl
    /home/user/venvs/sim/bin/python ios/Tools/sitl_wind_sessions.py [name ...] [--drone s|l] [--jobs 2] [--save]

The wind comes from sim/ (steady wind plus Dryden turbulence of 18 percent, the gusts of sim/run_wind_hold.py) and blows from
before the take-off. Both drones carry their LiPo pack, which is rated for more wind (sim/results/ratings.json), and fly over an open field;
"careful" is the same walk in careful mode, where the drone goes only where its sensors look, with the depth of the 1x lens and without it.
The app's own rule to come home when the air streams at the drone with more than its rating is switched off here: the question is
how well it films, not when it gives up. What the synthetic camera assumes is in ios/README.md.
--save writes ios/TestResults/sitl_wind.json and .md.
"""
from __future__ import annotations

import argparse
import math
import tempfile
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from sitl_rig import Session, fly, rated, save, show, table
from sitl_sessions import kill, retraces

from run_wind_hold import GUSTS         # from sim/, on the path thanks to sitl_rig

TURBULENCE, FROM = 0.18, 200
PACK = "lipo"
RATED = {d: rated(d, PACK) for d in "sl"}       # mean, peak [m/s]
CONDITIONS = ("calm", "wind", "gusts")
FILMING = {"walk": "follow, 1.4 m/s", "run": "follow, 3.5 m/s", "orbit": "circle", "dronie": "dronie"}
LENSES = {"1x": "on", "0.5x": "off"}            # does the phone give depth?
BREEZES = {"s": (0, 3, 5, RATED["s"][0]), "l": (0, 5, 8, RATED["l"][0])}


class Weather:
    """Makes the wind and compares it with what the app believes. Also looks how long the drone stands still."""

    def __init__(self, mean: float, peak: float, gusts: bool = False):
        self.mean, self.peak, self.gusts, self.blows, self.measuring = mean, peak, gusts, False, False
        self.true: list[float] = []
        self.seen: list[tuple[float, float]] = []
        self.moved, self.stood = 0.0, 0.0

    def on_step(self, s: Session) -> None:
        if not self.blows:
            self.blows = True
            s.set_wind(self.mean, FROM, TURBULENCE if self.mean else 0)
        if not self.measuring or math.hypot(s.state.t_vn, s.state.t_ve) > 0.3:
            self.moved = s.state.t
        self.stood = max(self.stood, s.state.t - self.moved)
        if self.measuring and s.app.world.get("settled"):
            self.true.append(math.hypot(*s.state.wind[:2]))
            self.seen.append(tuple(s.app.world["wind"][:2]))

    def on_phase(self, s: Session, name: str) -> None:
        if name == "measuring":
            self.measuring = True
            for delay, length, off_axis in GUSTS if self.gusts else ():
                s.add_gust(self.peak - self.mean, length, delay, FROM + off_axis)
        elif name == "measured":
            self.measuring = False
        elif name == "kill":
            kill(s)

    def numbers(self) -> dict:
        if not self.true:
            return {}
        n, second = len(self.true), 20
        mean = sum(self.true) / n
        smooth = [sum(self.true[i:i + second]) / second for i in range(0, max(n - second, 1), 5)]
        app = sum(m for m, _ in self.seen) / n
        return {"true_wind": [round(mean, 1), round(max(smooth), 1)], "app_wind": [round(app, 1), round(max(g for _, g in self.seen), 1)],
                "app_wind_error": round(app - mean, 1), "stood_still_s": round(self.stood, 1)}


def one(drone: str, name: str, condition: str | float, runs: Path) -> dict:
    """`condition`: calm, wind or gusts; for the walks in careful mode the wind in m/s."""
    title, app = f"{name}, {condition}", ["--wind-rating", "off", "--obstacles", "careful" if name == "tree" else "open"]
    if careful := name.startswith("careful"):
        weather, seed = Weather(condition, condition), 1 + BREEZES[drone].index(condition)
        title, app = title + " m/s", ["--wind-rating", "off", "--obstacles", "careful", "--depth", LENSES[name.split()[1]]]
    else:
        weather, seed = Weather(*(RATED[drone] if condition != "calm" else (0, 0)), condition == "gusts"), CONDITIONS.index(condition) + 1
    try:
        r = fly(drone, "walk" if careful else name, PACK, name=title, runs=runs, on_step=weather.on_step, on_phase=weather.on_phase, seed=seed, app=app,
                finish=retraces if name == "lost phone" else None)
    except Exception:
        r = {"drone": f"Dragon-{drone.upper()}", "battery": PACK, "session": title, "passed": False, "numbers": {}, "wall_s": 0,
             "checks": [{"name": "driver", "ok": False, "detail": traceback.format_exc()[-800:]}]}
    r["numbers"].update(weather.numbers())
    show(r)
    return r


def triple(v: list | None, digits: int = 1) -> str:
    return " / ".join("-" if x is None else f"{x:.{digits}f}" for x in v) if v else "-"


def filming_row(r: dict) -> list:
    n, (what, condition) = r["numbers"], r["session"].split(", ")
    missed = [c["name"] for c in r["checks"] if not c["ok"]]
    limits = ", ".join(f"{k} {v:.0f} s" for k, v in sorted(n.get("limits_s", {}).items(), key=lambda x: -x[1]) if v >= 0.5)
    return [FILMING[what], condition, triple(n.get("framing_deg")), triple(n.get("distance_m")), n.get("outside_s", "-"), n.get("cut_s", "-"),
            triple(n.get("lean_deg"), 0), limits or "-", f"{triple(n.get('true_wind'))} ({n['app_wind_error']:+.1f})" if "app_wind_error" in n else "-",
            ", ".join(missed) or "all met"]


def careful_row(r: dict) -> list:
    n, (what, wind) = r["numbers"], r["session"].split(", ")
    missed = [c["name"] for c in r["checks"] if not c["ok"]]
    return [what.split()[1], wind, triple(n.get("distance_m")), n.get("stood_still_s", "-"), triple(n.get("framing_deg")), n.get("outside_s", "-"), ", ".join(missed) or "all met"]


CAREFUL_HEAD = ["Lens", "Wind", "Distance error, m", "Stood still, s", "Framing error, degrees", "Out of picture, s", "Marks missed"]
HEAD = ["Shot", "Air", "Framing error, degrees", "Distance error, m", "Out of picture, s", "Cut off, s", "Lean, degrees", "Limits that acted",
        "True wind mean / gust (app's mean is off by)", "Marks missed"]


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("names", nargs="*", help="walk, run, orbit, dronie, lost phone, tree, careful; default: all")
    a.add_argument("--drone", choices=("s", "l"))
    a.add_argument("--jobs", type=int, default=2)
    a.add_argument("--runs", type=Path, default=Path(tempfile.gettempdir()) / "dragon-sitl-wind")
    a.add_argument("--save", action="store_true")
    o = a.parse_args()
    drones = [o.drone] if o.drone else ["s", "l"]
    jobs = [(d, n, c) for d in drones for n in FILMING for c in CONDITIONS] + [(d, n, "wind") for d in drones for n in ("lost phone", "tree")]
    jobs += [(d, f"careful {lens}", wind) for d in drones for lens in LENSES for wind in BREEZES[d]]
    jobs = [j for j in jobs if not o.names or j[1] in o.names or j[1].split()[0] in o.names]
    with ThreadPoolExecutor(o.jobs) as pool:
        results = list(pool.map(lambda j: one(*j, o.runs), jobs))
    text = ""
    for d in drones:
        rows = [r for r in results if r["drone"] == f"Dragon-{d.upper()}"]
        text += f"## Dragon-{d.upper()}, wind {RATED[d][0]} m/s, gusts to {RATED[d][1]} m/s\n\n"
        text += table([filming_row(r) for r in rows if r["session"].split(", ")[0] in FILMING], HEAD) + "\n"
        text += "Following the walk in careful mode:\n\n"
        text += table([careful_row(r) for r in rows if r["session"].startswith("careful")], CAREFUL_HEAD) + "\n"
        for r in rows:
            if r["session"].split(", ")[0] not in FILMING and not r["session"].startswith("careful"):
                text += f"- {r['session']}: {'passed' if r['passed'] else 'FAILED'}. " + "; ".join(
                    f"{'' if c['ok'] else 'NOT '}{c['name']}: {c['detail']}" for c in r["checks"]) + "\n"
        text += "\n"
    print(text)
    if o.save:
        save("sitl_wind", "Filming in wind: the app's logic with the real ArduCopter code", results,
             "Three numbers are the median, the value that 95 % of the pictures stay below, and the worst. Marks: the person's middle within 8° of its "
             "place in 95 % of the pictures, never outside the picture, cut off in less than 1 % of them, never nearer than the keep-out distance; "
             "for walk and circle also the distance within 2 m (S) or 3 m (L) in 95 %. "
             "Made by `ios/Tools/sitl_wind_sessions.py --save`.\n\n" + text, rated={f"Dragon-{d.upper()}": RATED[d] for d in drones})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
