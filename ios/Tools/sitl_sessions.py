#!/usr/bin/env python3
"""Flies whole sessions of the app's flight logic against ArduCopter's simulator: normal flights and everything that may go
wrong, for both drones.

    swift build -c release --product dragon-sitl
    /home/user/venvs/sim/bin/python ios/Tools/sitl_sessions.py [name ...] [--drone s|l] [--jobs 2] [--save]

The app (dragon-sitl) checks, arms, takes off, films and lands by itself. This program plays the rest of the world: it kills
the app, switches the satellites off, makes wind, or presses a button on a laptop. The sessions are described in
ios/DragonKit/Sources/dragon-sitl/Sessions.swift. --save writes ios/TestResults/sitl_sessions.json and .md.
"""
from __future__ import annotations

import argparse
import math
import tempfile
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from sitl_rig import BRAKE, GUIDED, LAND, PACKS, RTL, SMART_RTL, Session, fly, ml, save, show, table


def by_drone(s: Session, small, large):
    return small if s.drone == "s" else large


def person(s: Session) -> tuple[float, float]:
    n, e, _ = s.app.world["person"]
    return n, e


def away_from(s: Session, point: tuple[float, float]) -> float:
    return math.dist((s.state.t_n, s.state.t_e), point)


def set_mode(mode: int):
    def press(s: Session) -> None:
        s.laptop.command_long_send(1, 1, ml.MAV_CMD_DO_SET_MODE, 0, ml.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, 0, 0, 0, 0, 0)
    return press


def satellites(on: bool):
    return lambda s: s._param_set("SIM_GPS1_ENABLE", int(on))


def wind(small: float, large: float, turbulence: float = 0.18):
    return lambda s: s.set_wind(by_drone(s, small, large), 200, turbulence)


def kill(s: Session) -> None:
    s.app.kill()


# ------------------------------------------------------------------------------------- after the app has been killed
def alone(s: Session) -> tuple[int, float, bool]:
    """The flight controller goes on without the app: its new mode, when it changed, and whether it got down."""
    t0 = s.state.t
    s.advance_for(15, until=lambda st: st.mode != GUIDED)
    mode, after = s.state.mode, s.state.t - t0
    down = s.advance_for(600, until=lambda st: not st.armed)
    return mode, after, down


def retraces(s: Session, out: dict) -> None:
    far = math.hypot(s.state.t_n, s.state.t_e)
    mode, after, down = alone(s)
    s.check("flies back the way it came", mode == SMART_RTL and after < 6, f"SmartRTL {after:.1f} s after the phone went silent, {far:.0f} m away" if mode == SMART_RTL else f"mode {mode}")
    s.check("lands where it started", down and away_from(s, (0, 0)) < 2, f"{away_from(s, (0, 0)):.2f} m from the take-off point")


def retraces_in_time(s: Session, out: dict) -> None:
    """After the longest path that the app allows: home before the battery makes the flight controller land wherever it is."""
    told, t0 = s.app.message("phase"), s.state.t
    if not told:
        return      # it has ended before that; its own checks say why
    retraces(s, out)
    needed, modes = s.state.t - t0, s.mode_names(t0)
    left = PACKS[s.drone, s.battery]["capacity_mah"] - s.get_param("BATT_CRT_MAH") - s.state.used_mah
    out["numbers"].update({k: told[k] for k in ("path_m", "away_m", "back_s")}, back_flown_s=round(needed), left_until_critical_mah=round(left))
    s.check("before the battery makes it land", modes == ["SMART_RTL"] and left > 0,
            f"{told['path_m']:.0f} m of path took {needed:.0f} s, the app had reckoned with {told['back_s']:.0f} s; {left:.0f} mAh were left until “critical”")


def comes_to_the_person(s: Session, out: dict) -> None:
    where = person(s)
    mode, after, down = alone(s)
    off, home = away_from(s, where), away_from(s, (0, 0))
    out["numbers"].update(from_the_person_m=round(off, 1), from_the_take_off_point_m=round(home, 1))
    s.check("returns to the point near the person", mode == RTL and after < 6, f"mode {mode} after {after:.1f} s")
    s.check("lands near the person, not on them", down and by_drone(s, 3.5, 7) < off < by_drone(s, 18, 28), f"{off:.1f} m from the person, {home:.0f} m from the take-off point")


def starts_again(s: Session) -> None:
    """The app crashes and is opened again at once."""
    checks = [{k: v for k, v in m.items() if k != "kind"} for m in s.app.messages if m["kind"] == "check"]
    s.app.kill()
    s.checks += checks
    s.start_app("resume")


# ---------------------------------------------------------------------------------------------- what else to check
def says(part: str):
    def look(s: Session, out: dict) -> None:
        reasons = " ".join(out["numbers"].get("reasons", []))
        s.check(f"and says why ({part})", part in reasons, reasons)
    return look


def settings_are_back(s: Session, out: dict) -> None:
    """Whatever an earlier flight or another tool has left behind, the flight went with the right return settings."""
    values = {n: s.get_param(n) for n in ("FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ACTION", "BATT_CAPACITY")}
    s.check("has put the settings right", values["FS_GCS_ENABLE"] == 4 and values["BATT_FS_LOW_ACT"] == 4 and values["FENCE_ACTION"] == 5, str(values))


def stays_in_guided(s: Session, out: dict) -> None:
    s.check("nobody else took over", set(s.mode_names()) <= {"STABILIZE", "GUIDED", "LAND"}, " ".join(s.mode_names()))


def empty_folder() -> str:
    return tempfile.mkdtemp(prefix="no-scripts-")


#  name: (session of dragon-sitl, options)
SESSIONS: dict[str, tuple[str, dict]] = {
    "follow, circle, come back": ("flight", {}),
    "plan": ("plan", {}),
    "until the battery is low": ("endurance", dict(limit=1800, speedup=12)),
    "first hop": ("hop", dict(first_flights=True)),
    "first flights": ("first flights", dict(first_flights=True)),
    "play dead": ("play dead", {}),
    "stop and hold": ("stop", {}),
    "P1 app hangs": ("freeze", {}),
    "P1 velocity commands get lost": ("stall", {}),
    "P1 phone dies": ("lost phone", dict(phases={"kill": kill}, finish=retraces)),
    "P1 phone dies after a long way": ("last moment", dict(limit=1500, before=wind(4, 7), phases={"kill": kill}, finish=retraces_in_time)),
    "P1 app starts again in the air": ("lost phone", dict(phases={"kill": starts_again})),
    "P2 laptop brakes, then lands": ("laptop", dict(phases={"laptop: brake": set_mode(BRAKE), "laptop: land": set_mode(LAND)})),
    "P2 nobody gives orders": ("no orders", dict(phases={"laptop: brake": set_mode(BRAKE)})),
    "P6 roof": ("roof", dict(app=["--light", "sun"])),        # in the shade the sensor sees this roof before the start
    "P7 landing in wind": ("landing in wind", dict(before=wind(7, 11))),
    "P8 satellites lost, low": ("satellites lost low", dict(phases={"satellites off": satellites(False), "satellites on": satellites(True)}, before=wind(4, 5, 0.1))),
    "P8 satellites lost, high": ("satellites lost high", dict(phases={"satellites off": satellites(False)}, before=wind(4, 5, 0.1))),
    "P8 start without satellites": ("no satellites", dict(changes={"SIM_GPS1_ENABLE": 0}, app=["--satellites", "off"])),
    "P9 moving return point, phone dies": ("lost phone", dict(app=["--profile", "open"], phases={"kill": kill}, finish=comes_to_the_person)),
    "P10 settings left over": ("walk", dict(changes={"FS_GCS_ENABLE": 1, "BATT_FS_LOW_ACT": 2, "FENCE_ACTION": 1}, finish=settings_are_back)),
    "P13 no guard script": ("refuses", dict(scripts=empty_folder, finish=says("guard"))),
    "wrong safety setting": ("refuses", dict(changes={"FS_GCS_TIMEOUT": 60}, finish=says("FS_GCS_TIMEOUT"))),
    "too few satellites": ("refuses", dict(changes={"SIM_GPS1_NUMSATS": 5}, finish=says("atellites"))),
    "edge of the area": ("edge", dict(finish=stays_in_guided)),
    "too much wind": ("too much wind", dict(phases={"wind": wind(10.5, 15)})),
    "person gone": ("person gone", {}),
    "person found again": ("person found", {}),
    "careful mode in full sunshine": ("sunshine", dict(app=["--light", "sun"])),
    "tree in the way": ("tree", {}),
    "circle cut by a house": ("house", {}),
}


def one(drone: str, name: str, runs: Path) -> dict:
    session, options = SESSIONS[name]
    options = {k: v() if k == "scripts" else v for k, v in options.items()}
    phases, before = options.pop("phases", {}), options.pop("before", None)
    started = []

    def on_step(s: Session) -> None:
        if before and not started:
            started.append(True)
            before(s)
    try:
        r = fly(drone, session, name=name, runs=runs, on_phase=lambda s, p: phases[p](s) if p in phases else None, on_step=on_step, **options)
    except Exception:       # a mistake in this program is a failure, too, but must not stop the others
        r = {"drone": f"Dragon-{drone.upper()}", "battery": "liion", "session": name, "passed": False, "numbers": {}, "wall_s": 0,
             "checks": [{"name": "driver", "ok": False, "detail": traceback.format_exc()[-800:]}]}
    show(r)
    return r


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("names", nargs="*", help="parts of session names; default: all")
    a.add_argument("--drone", choices=("s", "l"))
    a.add_argument("--jobs", type=int, default=2)
    a.add_argument("--runs", type=Path, default=Path(tempfile.gettempdir()) / "dragon-sitl")
    a.add_argument("--save", action="store_true")
    o = a.parse_args()
    names = [n for n in SESSIONS if not o.names or any(x.lower() in n.lower() for x in o.names)]
    jobs = [(d, n) for n in names for d in ([o.drone] if o.drone else ["s", "l"])]
    with ThreadPoolExecutor(o.jobs) as pool:
        results = list(pool.map(lambda j: one(*j, o.runs), jobs))
    good = sum(r["passed"] for r in results)
    print(f"{good} of {len(results)} sessions passed")
    if o.save:
        rows = []
        for n in names:
            pair = [next((r for r in results if r["session"] == n and r["drone"] == f"Dragon-{d}"), None) for d in "SL"]
            failed = [f"{r['drone'][-1]}: {c['name']} ({c['detail']})" for r in pair if r for c in r["checks"] if not c["ok"]]
            rows.append([n, *("-" if r is None else "pass" if r["passed"] else "**fail**" for r in pair), "; ".join(failed)[:400]])
        save("sitl_sessions", "Simulated flights of the app's logic with the real ArduCopter code", results,
             f"{good} of {len(results)} sessions passed. Made by `ios/Tools/sitl_sessions.py --save`.\n\n"
             + table(rows, ["Session", "Dragon-S", "Dragon-L", "What failed"]))
    return 0 if good == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
