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

from sitl_rig import BRAKE, GUARD_SCRIPTS, GUIDED, LAND, MODES, OTHER_PACK, RTL, SMART_RTL, STANDARD_PACK, Session, fly, ml, rated, save, show, table
import reserve  # noqa: E402  ardupilot/tools, on the path thanks to sitl_rig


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


def drift(north: float):
    """The satellite position wanders north, m in a minute, from the start of the motors. The drone goes south as fast without knowing it."""
    def step(s: Session) -> None:
        now = s.state.t
        if not s.state.armed:
            s.drift = (now, now)
        elif now - s.drift[1] > 0.4:
            s.drift = (s.drift[0], now)
            s._param_set("SIM_GPS1_GLTCH_X", math.degrees(north / 60 * (now - s.drift[0]) / 6_378_137))
    return step


def wind(share: float, turbulence: float = 0.18):
    """Times the strongest mean wind that the drone may fly in with its pack. Walking against it comes on top."""
    return lambda s: s.set_wind(share * rated(s.drone, s.battery)[0], 200, turbulence)


def kill(s: Session) -> None:
    s.app.kill()


def kill_on_a_walk(**profile):
    """The phone dies, but first: are the settings for this walk in force (rules P10 and P15)? `height`: what the way home may have to go
    down, for both drones; `radius`: whether there is a way home at all."""
    height, returns = profile.pop("height"), profile.pop("returns")

    def look(s: Session) -> None:
        radius = reserve.SMALL[s.drone][0]
        in_force(s, FENCE_RADIUS=radius + s.files["FENCE_MARGIN"], BATT_LOW_MAH=reserve.reserve_mah(s.drone, s.battery, radius if returns else 0, by_drone(s, *height)), **profile)
        kill(s)
    return look


def height_sensor(s: Session) -> None:
    """The simulated sensor that looks down is replaced by one whose readings come from here, so that they can be wrong."""
    legs = s.files["RNGFND1_GNDCLR"]
    seen = legs + 0.03 if getattr(s, "blocked", False) else legs + max(0.0, -s.state.t_d)
    s.laptop.distance_sensor_send(int(s.state.t * 1000), 2, 4000, int(min(4000, 100 * seen)), 0, 9, 25, 0)


def way_home_with_blocked_sensor(mode: int) -> dict:
    """Something sticks to the sensor that looks down: "almost standing" from now on."""
    return dict(changes={"RNGFND1_TYPE": 10}, always=height_sensor,
                phases={"block the height sensor": lambda s: setattr(s, "blocked", True), "way home": set_mode(mode)})


def handset(**switches):
    """The stop switch: `on`, `land`, `motors_off`."""
    def press(s: Session) -> None:
        for name, value in switches.items():
            setattr(s.radio, name, value)
    return press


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
    left = s.files["BATT_CAPACITY"] - s.files["BATT_CRT_MAH"] - s.state.used_mah
    out["numbers"].update({k: told[k] for k in ("path_m", "away_m", "back_s")}, back_flown_s=round(needed), left_until_critical_mah=round(left))
    # "Low" may come just after the touch-down, when it has nothing left to do.
    s.check("before the battery makes it land", modes[:1] == ["SMART_RTL"] and set(modes) <= {"SMART_RTL", "LAND"} and left > 0,
            f"{told['path_m']:.0f} m of path took {needed:.0f} s, the app had reckoned with {told['back_s']:.0f} s; {left:.0f} mAh were left until “critical”")


def comes_to_the_person(s: Session, out: dict) -> None:
    where = person(s)
    mode, after, down = alone(s)
    off, home = away_from(s, where), away_from(s, (0, 0))
    out["numbers"].update(from_the_person_m=round(off, 1), from_the_take_off_point_m=round(home, 1))
    s.check("returns to the point near the person", mode == RTL and after < 6, f"mode {mode} after {after:.1f} s")
    s.check("lands near the person, not on them", down and by_drone(s, 3.5, 7) < off < by_drone(s, 18, 28), f"{off:.1f} m from the person, {home:.0f} m from the take-off point")


def lands_where_it_is(s: Session, out: dict) -> None:
    """A walk among obstacles: no way back, and above all no climb into what is overhead."""
    place, height, heights = (s.state.t_n, s.state.t_e), -s.state.t_d, [0.0]
    before, s.on_step = s.on_step, lambda x: heights.append(-x.state.t_d)
    mode, after, down = alone(s)
    s.on_step = before
    off, rise = away_from(s, place), max(heights) - height
    out["numbers"].update(from_the_take_off_point_m=round(away_from(s, (0, 0)), 1), moved_m=round(off, 2), climbed_m=round(rise, 2))
    s.check("lands where it is", mode == LAND and after < 6 and down and off < 2, f"{MODES.get(mode, mode)} {after:.1f} s after the phone went silent, {off:.2f} m to the side, "
            f"{away_from(s, (0, 0)):.0f} m from the take-off point")
    s.check("does not climb", rise < 0.5, f"{rise:.2f} m higher than it flew")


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


# What the app changes for one flight (rules P10 and P15).
PER_FLIGHT = ("FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "FENCE_ACTION", "FENCE_RADIUS", "FENCE_ALT_MAX", "BATT_LOW_MAH")


def per_flight(s: Session) -> dict[str, float]:
    return {n: s.get_param(n) for n in PER_FLIGHT}


def in_force(s: Session, **differs: float) -> None:
    """In the air: the files' values but for these."""
    values = per_flight(s)
    s.check("has the settings of this flight", values == {**{n: s.files[n] for n in PER_FLIGHT}, **differs}, str(values))


def close_and_low(s: Session) -> None:
    """P15: the usual fence with the battery level that fits it."""
    radius, height = reserve.SMALL[s.drone]
    in_force(s, FENCE_RADIUS=radius + s.files["FENCE_MARGIN"], FENCE_ALT_MAX=height + reserve.CEILING_BELOW_FENCE, BATT_LOW_MAH=reserve.reserve_mah(s.drone, s.battery, radius, height))


def settings_are_back(s: Session, out: dict) -> None:
    """Afterwards the flight controller holds what its files say, whatever an earlier flight or another tool had left behind."""
    values = per_flight(s)
    s.check("has put the settings right", values == {n: s.files[n] for n in PER_FLIGHT}, str(values))


def by_the_app(s: Session, out: dict) -> None:
    s.check("it was the app that stopped them", out["numbers"].get("stopped_by") == "app", f"by the {out['numbers'].get('stopped_by')}")


def stays_in_guided(s: Session, out: dict) -> None:
    s.check("nobody else took over", set(s.mode_names()) <= {"STABILIZE", "GUIDED", "LAND"}, " ".join(s.mode_names()))


def empty_folder() -> str:
    return tempfile.mkdtemp(prefix="no-scripts-")


def guard_without_motor_stop() -> str:
    """The guard script, but for the part that stops the motors after a landing in wind."""
    name, begin = "dragon_guard.lua", "local function ground_guard()\n"
    text = (GUARD_SCRIPTS / name).read_text()
    assert begin in text
    folder = Path(tempfile.mkdtemp(prefix="guard-"))
    (folder / name).write_text(text.replace(begin, begin + "  if true then return end\n"))
    return str(folder)


# The flight controller compares the script with a checksum; -1 = it does not.
ANY_SCRIPT = {"SCR_LD_CHECKSUM": -1, "SCR_RUN_CHECKSUM": -1}


# Each drone flies with its standard pack, but for the sessions with the other one.
#  name: (session of dragon-sitl, options)
SESSIONS: dict[str, tuple[str, dict]] = {
    "follow, circle, come back": ("flight", dict(phases={"measuring": close_and_low}, finish=settings_are_back)),
    "come back while the person walks on": ("walks on", {}),
    "plan": ("plan", {}),
    "until the battery is low": ("endurance", dict(limit=1800, speedup=12)),
    "until the battery is low, other pack, in wind": ("endurance", dict(limit=1800, speedup=12, battery=OTHER_PACK, before=wind(0.6))),
    "first hop": ("hop", dict(first_flights=True, phases={"land now on": handset(land=True)})),
    "first flights": ("first flights", dict(first_flights=True)),
    "play dead": ("play dead", {}),
    "first flights, play dead": ("play dead", dict(first_flights=True)),
    "stop and hold": ("stop", {}),
    "P1 app hangs": ("freeze", {}),
    "P1 velocity commands get lost": ("stall", {}),
    "P1 phone dies": ("lost phone", dict(phases={"kill": kill}, finish=retraces)),
    # The gusts of such a long flight go above the rating at times, and the app would come back because of them.
    "P1 phone dies after a long way": ("last moment", dict(limit=1500, app=["--wind-rating", "off"], before=wind(0.6), phases={"kill": kill}, finish=retraces_in_time)),
    "P1 phone dies after a long way, other pack": ("last moment", dict(limit=1500, app=["--wind-rating", "off"], battery=OTHER_PACK, before=wind(0.6), phases={"kill": kill},
                                                                       finish=retraces_in_time)),
    "P1 app starts again in the air": ("lost phone", dict(phases={"kill": starts_again})),
    "P2 laptop brakes, then lands": ("laptop", dict(phases={"laptop: brake": set_mode(BRAKE), "laptop: land": set_mode(LAND)})),
    "P2 nobody gives orders": ("no orders", dict(phases={"laptop: brake": set_mode(BRAKE)})),
    "P6 roof": ("roof", dict(app=["--ring", "on", "--light", "dusk"])),       # only the ring, an option, looks up, and by day not far enough
    "P7 landing in wind": ("landing in wind", dict(app=["--wind-rating", "off"], before=wind(1))),
    "P7 landing in wind, other pack": ("landing in wind", dict(app=["--wind-rating", "off"], battery=OTHER_PACK, before=wind(1))),
    "P7 landing in wind, without the script's stop": ("landing in wind", dict(
        scripts=guard_without_motor_stop, changes=ANY_SCRIPT, app=["--wind-rating", "off", "--differ", ",".join(f"{k}={v}" for k, v in ANY_SCRIPT.items())],
        before=wind(1), finish=by_the_app)),
    "P7 height sensor blocked, way home along the path": ("height sensor blocked", way_home_with_blocked_sensor(SMART_RTL)),
    "P7 height sensor blocked, straight way home": ("height sensor blocked", way_home_with_blocked_sensor(RTL)),
    "P8 satellites lost, low": ("satellites lost low", dict(phases={"satellites off": satellites(False), "satellites on": satellites(True)}, before=wind(0.5, 0.1))),
    "P8 satellites lost, high": ("satellites lost high", dict(phases={"satellites off": satellites(False)}, before=wind(0.5, 0.1))),
    "P8 start without satellites": ("no satellites", dict(changes={"SIM_GPS1_ENABLE": 0}, app=["--satellites", "off"])),
    "P9 walk in open country, phone dies": ("lost phone", dict(app=["--walk", "on", "--obstacles", "open"], finish=comes_to_the_person, phases={"kill": kill_on_a_walk(
        FS_GCS_ENABLE=1, BATT_FS_LOW_ACT=2, FENCE_ACTION=1, returns=True, height=(8 + 5, 60 + 5))})),
    "P10 walk among obstacles, phone dies": ("lost phone", dict(app=["--walk", "on"], finish=lands_where_it_is, phases={"kill": kill_on_a_walk(
        FS_GCS_ENABLE=5, BATT_FS_LOW_ACT=1, FENCE_ACTION=2, returns=False, height=(8, 60))})),
    "P10 settings left over": ("walk", dict(changes={"FS_GCS_ENABLE": 1, "BATT_FS_LOW_ACT": 2, "FENCE_ACTION": 1}, finish=settings_are_back)),
    "P13 no guard script": ("refuses", dict(scripts=empty_folder, finish=says("guard"))),
    "P13 no scanner": ("refuses", dict(app=["--scanner", "off"], finish=says("scanning LiDAR"))),
    "P13 walk in open country without a scanner": ("refuses", dict(app=["--walk", "on", "--obstacles", "open", "--scanner", "off", "--ring", "on"],
                                                                    finish=says("needs its scanning LiDAR"))),
    "P13 stop switch silent": ("refuses", dict(before=handset(on=False), finish=says("does not hear the stop switch"))),
    "P13 “land now” is off": ("refuses", dict(owner=False, before=handset(land=False), finish=says("“Land now” is off"))),
    "P13 “motors off” is on": ("refuses", dict(owner=False, before=handset(motors_off=True), finish=says("“Motors off” is on"))),
    "from the screen to the motors": ("start", dict(owner=False, phases={"land now on": handset(land=True), "land now off": handset(land=False)})),
    "answers to the take-off get lost": ("lost answers", {}),
    "P14 “land now” in the air": ("land now", dict(phases={"switch on": handset(land=True), "switch back": handset(land=False)})),
    "P14 “motors off” in the air": ("motors off", dict(phases={"switch on": handset(land=True), "motors off": handset(motors_off=True)})),
    "P14 stop switch falls silent in the air": ("stop switch silent", dict(phases={"silent": handset(on=False), "back": handset(on=True)})),
    "wrong safety setting": ("refuses", dict(changes={"FS_GCS_TIMEOUT": 60}, finish=says("FS_GCS_TIMEOUT"))),
    "too few satellites": ("refuses", dict(changes={"SIM_GPS1_NUMSATS": 5}, finish=says("atellites"))),
    "edge of the area": ("edge", dict(finish=stays_in_guided)),
    "edge of the area, in wind": ("edge", dict(app=["--wind-rating", "off"], before=wind(1), finish=stays_in_guided)),
    "too much wind": ("too much wind", dict(phases={"wind": wind(1.5)})),
    "person gone": ("person gone", {}),
    "person found again": ("person found", {}),
    "a stranger while the camera looks elsewhere": ("stranger", {}),
    "somebody else in the way": ("somebody in the way", {}),
    "asked to go low beside somebody": ("low beside somebody", {}),
    "asked to go low beside somebody, “stay there”": ("low beside somebody, stay there", {}),
    "tells nobody apart": ("nobody recognised", {}),
    "tells nobody apart any more": ("looks forgotten", {}),
    "rocket below a ceiling": ("ceiling", {}),
    "careful mode in full sunshine": ("sunshine", dict(app=["--light", "sun"])),
    "scanner silent": ("scanner silent", {}),
    "scanner silent, ring fitted": ("scanner silent", dict(app=["--ring", "on"])),
    "scanner silent in front of a wall, open field": ("scanner silent at a wall", {}),
    "scanner silent beside a wall, person in its way home": ("beside a wall without a scanner", {}),
    "hovers beside a wall": ("beside a wall for long", {}),
    "person walks up to it, walls all round": ("cornered", {}),
    "person walks up to it, walls all round, satellite position wanders": ("cornered", dict(app=["--satellites", "wander"], always=drift(1.5))),     # the wall behind it is south
    "person walks up to it, scanner silent": ("cornered without a scanner", {}),
    "person steps out of its way home": ("steps aside", {}),
    "person below it, scanner silent, on a walk": ("below it", dict(app=["--walk", "on"])),
    "tree in the way": ("tree", {}),
    "circle cut by a house": ("house", {}),
}


def one(drone: str, name: str, runs: Path) -> dict:
    session, options = SESSIONS[name]
    options = {k: v() if k == "scripts" else v for k, v in options.items()}
    phases, before, always = options.pop("phases", {}), options.pop("before", None), options.pop("always", None)
    battery = options.pop("battery", STANDARD_PACK)[drone]
    started = []

    def on_step(s: Session) -> None:
        if before and not started:
            started.append(True)
            before(s)
        if always:
            always(s)
    try:
        r = fly(drone, session, battery, name=name, runs=runs, on_phase=lambda s, p: phases[p](s) if p in phases else None, on_step=on_step, **options)
    except Exception:       # a mistake in this program is a failure, too, but must not stop the others
        r = {"drone": f"Dragon-{drone.upper()}", "battery": battery, "session": name, "passed": False, "numbers": {}, "wall_s": 0,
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
    jobs = [(d, n) for n in names for d in ([o.drone] if o.drone else ["s", "l"]) if SESSIONS[n][1].get("battery", STANDARD_PACK)[d]]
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
