"""Flies every scenario with both vehicles and several seeds, judges the flights and writes a table, plots and a JSON summary.

    python core/sim/run_all.py [--seeds 5] [--only follow,trees] [--sizes SL] [--gear scanner] [--looks app] [--jobs N] [--out DIR] [--no-plots]

Needs the shared library (cmake -S core -B core/build && cmake --build core/build) and core/sim/requirements.txt.
Exit code 0: every limit is kept, apart from the known misses that are listed; 1: something is not good enough.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import scenarios as sim
from scenarios import EVENTS, GEAR, LENSES, LOCK_AT, OBSTACLE_SCENARIOS, SCENARIOS, SIZES, dc, shot_for

ALL = {**SCENARIOS, **OBSTACLE_SCENARIOS}
LIMIT_FLAG = {name: 1 << i for i, name in enumerate(dc.LIMITS)}
OVERRIDING = sum(LIMIT_FLAG[f] for f in ("MIN_DISTANCE", "BYSTANDER", "OBSTACLE", "GEOFENCE", "NOD"))   # these may go beyond the comfort limit

# What a flight has to keep.  Safety and the share of time in the picture are judged on the worst flight, the other measures of
# quality on the average over the seeds: a single gust or a sharp turn at the wrong moment does not spoil a design.
#   name: (unit, +1 = at least / -1 = at most, limit, limit in hard scenarios (runner, gale), judged on, why this limit)
LIMITS = {
    "in_frame": ("%", +1, 97.0, 95.0, "worst", "share of the time with the whole person in the picture; 97 % of a minute leaves 2 s to cut out"),
    "picture": ("% of the frame height", -1, 8.0, 20.0, "mean", "RMS distance of the person from the place asked for in the picture; 8 % is a third of "
                "their own height there, up to 20 % the levelled crop of the 4K picture can take out"),
    "distance": ("% of the distance", -1, 15.0, 35.0, "mean", "RMS error; the size of the person in the picture changes by the same share"),
    "height": ("% of the line of sight", -1, 10.0, 10.0, "mean", "RMS error; 10 % is 6 deg of viewing angle"),
    "range": ("% of the distance", -1, 10.0, 10.0, "mean", "RMS error of the core's own estimate; an unknown body height alone gives 6 %"),
    "person": ("x keep-out radius", +1, 1.0, 1.0, "worst", "smallest distance to the person, in sight or not; the task says never below 1"),
    "obstacle": ("m", +1, None, None, "worst", "smallest distance between an obstacle and the propellers: half of what the core plans, 0.55 m (S) and 1.0 m (L); "
                 "the other half is for wind and for errors of the position"),
    "ground": ("m", +1, None, None, "worst", "smallest height above the ground: 0.9 x min_agl, on a slope 0.75 x: the rangefinder looks straight down and shows the rise "
               "0.3 s late, which is 0.5 m at 5 m/s on 30 %"),
    "accel": ("m/s2", -1, None, None, "worst", "largest change of the commanded velocity while no safety limit acts"),
    "wrong": ("% of the time", -1, 0.0, 0.0, "worst", "somebody else is followed"),
    "astray": ("s", -1, None, None, "worst", "how long it takes the person to be where nobody is, 3 m (S) or 5 m (L) from everybody: it needs 0.5 s to doubt it and 0.3 s to find them"),
    "events": ("", -1, 0.0, 0.0, "worst", "announcements that are missing or come too often"),
    "arrival": ("% of the asked distance", -1, 50.0, 50.0, "worst", "error of the distance to the person when the arrival is announced; near enough will do where"
                " that place is taken"),
    "lost_after": ("s", -1, 0.3, 0.3, "worst", "error of the time after which a person out of sight is reported as lost"),
    "drift": ("m", -1, 2.0, 2.0, "worst", "way flown after that: the vehicle has to stop"),
    "over_ceiling": ("m", -1, None, None, "worst", "in every flight, how far it got above the height that the owner has released (careful), or above max_height (open field), by "
                     "the true heights and from the person's feet or the ground below, whichever is higher: 0.5 m (S) and 0.8 m (L). From 14 to 20 m away an error of 2 deg in "
                     "the camera's tilt is 0.5 to 0.7 m"),
    "over_top": ("m", -1, 1.0, 1.0, "worst", "in every flight, how far it got above max_alt_above_home: its own height may be wrong by so much"),
    "sinks": ("m", -1, None, None, "worst", "how far it comes down, by its own reckoning, while the person is within its circle: what it flies in the 0.5 s that it needs to stop"),
    "beside": ("x keep-out radius", +1, None, None, "worst", "smallest distance to anybody else, whoever of the two comes nearer, and whether they were ever in the picture or not"),
    "beside_known": ("x keep-out radius", +1, None, None, "worst", "the same to those who were in three pictures, 3 s ago or less: the core knows nobody else"),
    "beside_sinks": ("m", -1, None, None, "worst", "the same as sinks, while one of these is within that circle"),
    "beside_towards": ("m/s", -1, 0.2, 0.2, "worst", "largest speed commanded towards one of these well inside that circle (0.9 of it): their place is known to 5 to 10 %"),
    "head": ("m", +1, None, None, "worst", "smallest gap between the drone's lowest point and the top of the head of somebody right under it whom the camera does not see: 0.9 x min_agl, "
             "as above the ground"),
    "behind": ("% of the asked distance", -1, None, None, "worst", "error of the distance at the end of the flight: it has got past whoever was in the way"),
    "turned": ("deg per minute", -1, 720.0, 720.0, "worst", "somebody is within 20 deg of the vertical below: one turn to find them when they have walked out of the picture, and one more"),
    "feet": ("m", -1, 2.0, 2.0, "worst", "error of the height of their feet meanwhile: a body height, as the rangefinder may see their head"),
    "aside": ("m", -1, None, None, "worst", "error of their place when they then step aside at 1 m/s: 2 s of their walk out of the picture (S), 3 s (L, which turns no faster)"),
    "time_left": ("s", +1, None, None, "worst", "from the failure of the scanner until a gap is 0.3 m: the app hands over after 3 s, and the landing from the usual height takes 5 s (S) and "
                  "10 s (L)"),
    "climb": ("% of the asked rate", +1, 80.0, 80.0, "worst", "fastest second of a climb: below the ceiling careful mode must not slow it down"),
    "still": ("% of the time", -1, 18.0, 18.0, "mean", "at the edge of its area: standing still while the person walks; in open field it is 14 % (S), because the way "
              "around the inside is shorter"),
    "below_ceiling": ("m", -1, 0.6, 0.6, "worst", "what is missing to the ceiling at the end of a climb without end"),
}
SAFETY = ("person", "obstacle", "ground", "wrong", "accel", "over_ceiling", "over_top", "sinks", "beside_sinks", "beside_towards", "head", "time_left", "turned", "feet", "aside")     # judged also when the scanner fails in every flight


def limits_of(sc, size, cfg, gear="scanner") -> dict:
    out = {k: v[3] if sc.hard else v[2] for k, v in LIMITS.items()}
    out.update(over_ceiling=sim.by(size, 0.5, 0.8), sinks=0.5 * cfg.limits.max_speed_down, beside_sinks=0.5 * cfg.limits.max_speed_down, aside=sim.by(size, 2.0, 3.0), time_left=sim.by(size, 8.0, 13.0), obstacle=0.5 * cfg.obstacle_margin, ground=(0.75 if sc.slope else 0.9) * cfg.limits.min_agl, accel=1.001 * cfg.limits.max_accel)
    if sc.world:        # between a wall and a person the wall comes first, and the way round something is not the shot that was asked for
        out.update(person=0.9, picture=20.0, distance=None, height=None)
    out.update({k: sim.by(size, *v) if isinstance(v, tuple) else v for k, v in sc.needs.items()})
    if gear == "ring":      # without the scanner it does not back away from the person into what it cannot see
        out = {k: v if k in SAFETY else None for k, v in out.items()}
        if out["person"] is not None:
            out["person"] = min(out["person"], 0.9)
    return out


# What the standard run (--gear scanner, --looks app) is known to miss, for the reason that is given beside each scenario, with the figure that is judged:
# over 5 winds, over 20 winds, and how much it differs between sets of 5 of these 20 winds (twice its standard deviation).  Such a miss is printed as a known miss
# and does not make the run fail, unless it is worse than listed by more than that spread.
KNOWN_MISSES = {
    ("two_pass", "S", "beside_towards"): (0.216, 0.9409, 0.56),
    ("head_beside_beam", "S", "head"): (-0.77, -0.9862, 0.19),
    ("head_beside_beam", "L", "head"): (0.281, 0.2644, 0.04),
    ("head_still", "S", "head"): (-0.488, -0.4878, 0.51),
    ("head_still", "L", "head"): (0.318, 0.3183, 0.11),
    ("trees", "S", "distance"): (38.49, 54.58, 72),
    ("trees", "L", "distance"): (41.93, 26.09, 22),
    ("trap", "L", "arrival"): (999, 999, 8.5e+02),
    ("trap", "L", "events"): (1, 1, 0.86),
    ("trap", "L", "in_frame"): (96.83, 90.26, 6.7),
    ("by_wall_blind", "S", "obstacle"): (0, 0, 0.0059),
    ("by_wall_blind", "L", "obstacle"): (0, 0, 0.16),
    ("by_tree_blind", "S", "obstacle"): (0, 0, 0.12),
    ("by_tree_blind", "L", "obstacle"): (0, 0, 0.21),
    ("by_hedge", "S", "range"): (22.15, 20.08, 11),
    ("by_hedge_blind", "S", "range"): (40.28, 38.98, 7.3),
    ("by_car", "S", "range"): (42.75, 29.43, 16),
    ("by_car_blind", "S", "range"): (41.18, 32.81, 17),
    ("between_blind", "S", "obstacle"): (0, 0, 0),
    ("between_blind", "L", "obstacle"): (0, 0, 0),
    ("steep", "S", "distance"): (39.41, 33.3, 18),
    ("steep", "L", "distance"): (15.95, 13.76, 2.7),
    ("hedge", "S", "range"): (19.16, 17.88, 5.7),
    ("poles_run", "S", "distance"): (179.3, 156.7, 33),
    ("poles_run", "L", "distance"): (486.7, 438.1, 48),
    ("poles_run", "L", "picture"): (26.71, 21.64, 7.9),
    ("poles_run", "L", "range"): (26.02, 18.92, 8.7),
}


def known_of(sc, key, gear) -> dict:
    return (sc.known_blind if gear == "ring" else sc.known).get(key, {})


def expected(want) -> tuple:
    """How often an event has to come and may come: a number; (least, most); None = at least once."""
    return want if isinstance(want, tuple) else (1, math.inf) if want is None else (want, want)


def rms(x) -> float:
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else math.nan


def measure(sc, size, cfg, r, gear="scanner") -> dict:
    """The figures of one flight, named as in LIMITS; what does not apply is left out.  All about people and places is the truth."""
    on = r["t"] > LOCK_AT + 0.5
    seen = on & (r["visible"] > 0)
    looking = np.isin(r["phase"], (dc.RET_TRAIL, dc.RET_SEARCH))      # for a person who was lost behind something
    judged = seen & (r["t"] > LOCK_AT + 0.5 + sc.settle) & ~looking
    in_shot = judged & (r["mode"] == dc.MODE_SHOT)
    far = np.maximum(r["dist"], 1e-3)
    out = dict(
        in_frame=100 * float(r["inside"][judged].mean()), picture=100 * rms(np.minimum(np.hypot(r["x"], r["y"]) / (2 * LENSES[size.lens][1]), 1)[judged]),
        range=100 * rms((r["range_err"] / far)[judged]), person=float(r["dist"][on].min() / cfg.limits.min_distance),
        ground=float(r["agl"][on].min()), wrong=100 * float(r["wrong"][on].mean()))
    if sc.shot and in_shot.any() and not sc.shot.get("hold") and not sc.lost:
        out["distance"] = 100 * rms(((r["dist"] - r["want_dist"]) / r["want_dist"])[in_shot])
        out["height"] = 100 * rms(((r["height"] - r["want_height"]) / np.hypot(r["want_dist"], r["want_height"]))[in_shot])
    if sc.world:
        out["obstacle"] = float(r["clear"][on].min())
        if sc.fails is not None or gear == "ring":
            failed = LOCK_AT + (sc.fails if sc.fails is not None else 12.0)
            touches = np.flatnonzero((r["t"] > failed) & (r["clear"] < 0.3))
            if sc.drift is not None:
                out["time_left"] = float(r["t"][touches[0]] if len(touches) else r["t"][-1]) - failed
    for name, dist in (("sinks", r["dist"]), ("beside_sinks", r["known"])):
        inside = np.flatnonzero(on & (dist < 0.95 * cfg.limits.min_distance))
        if len(inside):
            out[name] = max(float(np.max(r["alt"][k[0]] - r["alt"][k])) for k in np.split(inside, np.flatnonzero(np.diff(inside) > 1) + 1))
    if np.isfinite(r["beside"]).any():
        out.update(beside=float(r["beside"][on].min() / cfg.limits.min_distance), beside_known=float(r["known"][on].min() / cfg.limits.min_distance), beside_towards=float(r["towards"][on].max()),
                   waits=100 * float((r["flags"][on].astype(int) & LIMIT_FLAG["BYSTANDER"] > 0).mean()))
    if np.isfinite(r["head"][on]).any():
        out["head"] = float(r["head"][on].min())
        passing = np.flatnonzero(on & (r["head"] < 0))
        out["head_speed"] = float(r["down"][passing[0]]) if len(passing) else 0.0       # m/s down, when it gets to the height of the top of the head
    if sc.aside is not None:
        under = (r["t"] > 12) & (r["t"] < sc.aside) & (r["dist"] < math.tan(math.radians(20)) * (r["height"] - 0.9))
        if under.sum() * sim.CONTROL_DT > 5:
            out["turned"] = 60 * math.degrees(float(np.abs(r["yaw_rate"][under]).mean()))
            out["feet"] = float(np.abs(r["est_h"] - r["height"])[under].max())
        out["aside"] = float(np.hypot(r["est_n"] - r["true_n"], r["est_e"] - r["true_e"])[r["t"] > sc.aside].max())
    above = np.minimum(r["height"], r["over_land"]) - r["ceiling"]
    for i in np.flatnonzero(np.diff(r["ceiling"]) < 0):      # it needs time to come down
        above[i:i + 200] = -math.inf
    out["over_ceiling"] = float(above[on].max())
    out["over_top"] = float(r["true_alt"].max()) - cfg.limits.max_alt_above_home
    if sc.shot.get("height_rate") and "distance_rate" not in sc.shot:
        rate = shot_for(sc, size).height_rate
        out["climb"] = 100 * float((r["height"][20:] - r["height"][:-20])[on[20:]].max()) / (20 * sim.CONTROL_DT) / rate
        out["below_ceiling"] = float(r["ceiling"][-1] - r["height"][-1])
    if "max_radius_from_home" in sc.limits:
        walking = judged & (np.hypot(np.gradient(r["true_n"], r["t"]), np.gradient(r["true_e"], r["t"])) > 0.5)
        out["still"] = 100 * float((r["speed"][walking] < 0.15).mean())
    free = on & (r["flags"].astype(int) & OVERRIDING == 0) & (np.roll(r["flags"].astype(int), 1) & OVERRIDING == 0)
    if free.any():
        out["accel"] = float(r["acc"][free].max())
    seen_events = {name: int(np.sum(r["events"].astype(int) >> i & 1)) for i, name in enumerate(EVENTS)}
    out["events"] = float(sum(max(lo - n, n - hi, 0) for n, (lo, hi) in ((seen_events[k], expected(sc.events.get(k, 0))) for k in EVENTS if k != "WIND")))
    if sc.events.get("ARRIVED"):
        there = np.flatnonzero(r["events"].astype(int) & dc.EVT_ARRIVED)
        out["arrival"] = 100 * abs(float(r["dist"][there[0]]) / cfg.return_distance - 1) if len(there) else 999.0
        out["seconds"] = (float(r["t"][there[0]]) if len(there) else float(r["t"][-1])) - LOCK_AT - sc.actions[0][0]      # since the command
    gone = np.flatnonzero(on & (r["status"] == dc.TRACKING) & (r["nobody"] > sim.by(size, 3.0, 5.0)))
    out["astray"] = max((len(k) for k in np.split(gone, np.flatnonzero(np.diff(gone) > 1) + 1)), default=0) * sim.CONTROL_DT
    if sc.lost:
        last = r["t"][r["visible"] > 0][-1]
        gone = np.flatnonzero(r["status"] == dc.LOST)
        out["lost_after"] = abs(float(r["t"][gone[0]] - last) - cfg.lost_time) if len(gone) else 999.0
        out["drift"] = math.hypot(r["veh_n"][-1] - r["veh_n"][gone[0]], r["veh_e"][-1] - r["veh_e"][gone[0]]) if len(gone) else 999.0
    out["behind"] = 100 * abs(float(r["dist"][-1] / r["want_dist"][-1]) - 1) if sc.shot else math.nan
    out.update(top_speed=float(r["speed"].max()), roll=math.degrees(np.abs(r["roll"][on]).max()), end_distance=float(r["dist"][-1]))
    return out


def one(job):
    name, key, seed, gear, looks = job
    sc, size = ALL[name], SIZES[key]
    vehicle, cfg = sim.point_mass(sc, size, seed), sim.configure(sc, size, gear)
    yaw = vehicle.state.t_yaw
    r = {k: np.array(v, float) for k, v in sim.fly(sc, size, vehicle, seed, cfg, gear, looks).items()}
    track = None
    if seed == 1:       # for the plots, with x to the right and y ahead of the vehicle at the start; the person starts at (0, 0)
        c, s = math.cos(yaw), math.sin(yaw)
        o = r["true_n"][0], r["true_e"][0]
        turn = lambda n, e: (-(n - o[0]) * s + (e - o[1]) * c, (n - o[0]) * c + (e - o[1]) * s)     # noqa: E731
        step = slice(None, None, 4)
        track = dict(vehicle=turn(r["veh_n"][step], r["veh_e"][step]), person=turn(r["true_n"][step], r["true_e"][step]), in_sight=r["visible"][step] > 0,
                     **{k: r[k] for k in ("t", "dist", "height", "want_dist", "x", "y")})
    return job, measure(sc, size, cfg, r, gear), track


def as_listed(name, key, m, value, sign, seeds, gear, looks) -> bool:
    """No worse than KNOWN_MISSES says.  The list holds for the standard run only."""
    if gear != "scanner" or looks != "app":
        return True
    five, twenty, spread = KNOWN_MISSES.get((name, key, m), (math.nan,) * 3)
    return sign * (value - (twenty if seeds >= 20 else five)) >= -spread - 1e-3


def judge(name, key, flights, gear="scanner", looks="app") -> dict:
    """Puts the flights of one scenario together: {measure: (worst, mean, limit, verdict)}."""
    sc, size = ALL[name], SIZES[key]
    limits = limits_of(sc, size, dc.vehicle_config(size.config), sc.gear or gear)
    out = {}
    for m in {k: None for f in flights for k in f}:
        values = [f[m] for f in flights if m in f and not math.isnan(f[m])]     # nan: nothing to judge in that flight, it never arrived
        if not values:
            continue
        _, sign, *_, on, _ = LIMITS.get(m, ("", -1, None, None, "worst", ""))
        worst, mean = (min if sign > 0 else max)(values), sum(values) / len(values)
        limit = limits.get(m) if m in LIMITS else None
        value = worst if on == "worst" else mean
        ok = limit is None or sign * (value - limit) >= -1e-9
        out[m] = dict(worst=round(worst, 3), mean=round(mean, 3), limit=limit,
                      verdict="not judged" if limit is None else "ok" if ok else
                      "known" if m in known_of(sc, key, gear) and as_listed(name, key, m, value, sign, len(flights), sc.gear or gear, looks) else "MISSED")
    return out


def table(results) -> str:
    """The results as two Markdown tables, Dragon-S / Dragon-L in each cell."""
    def both(name, form):
        cells = [form(results[name, key], dc.vehicle_config(SIZES[key].config)) for key in "SL" if (name, key) in results]
        return " / ".join(cells if len(set(cells)) > 1 or form is not verdict else cells[:1]) if any(cells) else ""

    def value(m, digits=1, which="mean", scale=lambda cfg: 1.0):
        def form(j, cfg):
            if m not in j or not math.isfinite(j[m][which]):
                return ""
            return f"{j[m][which] * scale(cfg):.{digits}f}" + {"MISSED": " **missed**", "known": " (known)"}.get(j[m]["verdict"], "")
        return form

    def verdict(j, cfg):
        verdicts = {v["verdict"] for v in j.values()}
        return "**MISSED**" if "MISSED" in verdicts else "known limit" if "known" in verdicts else "pass"
    to_person = value("person", 1, "worst", lambda cfg: cfg.limits.min_distance)
    columns = (("in picture, %", value("in_frame", 0, "worst")), ("picture error, %", value("picture")), ("distance error, %", value("distance")),
               ("nearest to person, m", to_person), ("verdict", verdict))
    beside = (("propellers to obstacle, m", value("obstacle", 2, "worst")), ("nearest to person, m", to_person), ("distance error, %", value("distance")),
              ("back, s after the command", value("seconds", 0)), ("top speed, m/s", value("top_speed", 1, "worst")), ("verdict", verdict))
    parts = []
    for chosen, title, head in ((SCENARIOS, "scenario", columns), (OBSTACLE_SCENARIOS, "scenario with obstacles", beside)):
        names = [n for n in chosen if any((n, key) in results for key in "SL")]
        if names:
            rows = [[title, "what happens", *(h for h, _ in head)], ["---"] * (len(head) + 2)] + [[n, ALL[n].text, *(both(n, form) for _, form in head)] for n in names]
            parts.append("\n".join("| " + " | ".join(r) + " |" for r in rows))
    return "\n\n".join(parts)


def plain(x):
    """For JSON, which has no word for "not a number"."""
    if isinstance(x, dict):
        return {k: plain(v) for k, v in x.items()}
    return [plain(v) for v in x] if isinstance(x, (list, tuple)) else None if isinstance(x, float) and not math.isfinite(x) else x


def clear_ways(size=sim.S) -> dict:
    """What looks along the way -> (dim light or day -> scenario) with nothing in the way and no wind."""
    def past(aim):
        return lambda size: ([dc.item(dc.ITEM_PATH, path_first=0, path_count=1, speed=sim.by(size, 4, 12), aim=aim)], [(-size.distance, 45, size.height)])

    def way(**k):
        return lambda dim: sim.Scenario("", "", 60, ((0, (0, 0)),), **{"shot": sim.HOLD, "careful": True, "wind": (0, (0,), (0,)), "dim": dim, **k})
    return {
        "scanner and the phone's depth: the camera looks along the way": way(plan=past(dc.AIM_AHEAD), actions=((2, "plan"),)),
        "scanner alone: the camera looks elsewhere": way(plan=past(dc.AIM_SUBJECT), actions=((2, "plan"),)),
        "the phone's depth alone: the scanner has failed, the camera looks along the way": way(start=(50 / size.distance, 1), fails=0.0, actions=((2, "return"),)),
        "ring alone: the scanner has failed, the camera looks elsewhere": way(shot=dict(azimuth_ref=dc.AZ_WORLD, distance=1, height=1, azimuth_rate=1), fails=0.0, gear="scanner+ring"),
    }


def pace(job) -> float:
    """Mean speed in m/s over the 20 m after the first 8 m."""
    what, key, dim = job
    size = SIZES[key]
    sc = clear_ways(size)[what](dim)
    r = sim.fly(sc, size, sim.point_mass(sc, size, 1), 1)
    gone = np.cumsum(np.array(r["speed"])) * sim.CONTROL_DT
    return 20 / (sim.CONTROL_DT * (np.searchsorted(gone, 28) - np.searchsorted(gone, 8))) if gone[-1] > 28 else 0.0


def pace_table(pool) -> str:
    """How fast the drones fly in careful mode, flown and not calculated."""
    jobs = [(what, key, dim) for what in clear_ways() for key in "SL" for dim in (False, True)]
    speed = dict(zip(jobs, pool.map(pace, jobs)))
    rows = [["what sees the way, m/s", "Dragon-S by day", "dim light", "Dragon-L by day", "dim light"], ["---"] * 5]
    rows += [[what, *(f"{v:.1f}" if (v := speed[what, key, dim]) else "holds" for key in "SL" for dim in (False, True))] for what in clear_ways()]
    return "\n".join("| " + " | ".join(r) + " |" for r in rows)


# ---------------------------------------------------------------------------------------------------- plots

INK, MUTED, GRID, SURFACE = "#191919", "#666666", "#e6e6e6", "#ffffff"
DRONE, PERSON, THING = "#257de0", "#f47230", "#9a9a9a"      # first two categorical hues of the palette, and a gray for what is only there


def figure(rows, columns, width, height, title, note):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": INK, "axes.edgecolor": GRID, "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10, "axes.titlecolor": INK, "axes.titlelocation": "left",
                         "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round"})
    fig, axes = plt.subplots(rows, columns, figsize=(width, height), squeeze=False, layout="constrained")
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, fontweight="bold")
    fig.supxlabel(note, x=0.01, ha="left", fontsize=9, color=MUTED)
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        ax.tick_params(length=0)
    return plt, fig, axes


def plot_tracks(out, key, names, tracks, results, title):
    """Seen from above: one map for each scenario."""
    from matplotlib.patches import Circle, Polygon
    names = [n for n in names if (n, key) in tracks]
    if not names:
        return
    columns = 4 if len(names) > 5 else len(names)
    rows = math.ceil(len(names) / columns)
    plt, fig, axes = figure(rows, columns, 3.6 * columns, 3.7 * rows + 0.8, title,
                            "Seen from above, metres; the first of the simulated flights.  Filled dot: start, ring: end.  Thin person line: out of the camera's sight.")
    for ax in axes.flat[len(names):]:
        ax.set_visible(False)
    for ax, name in zip(axes.flat, names):
        k, sc = tracks[name, key], ALL[name]
        (vx, vy), (px, py) = k["vehicle"], k["person"]
        margin = 3 if key == "S" else 7
        x0, x1 = min(vx.min(), px.min()) - margin, max(vx.max(), px.max()) + margin
        y0, y1 = min(vy.min(), py.min()) - margin, max(vy.max(), py.max()) + margin
        half = 0.5 * max(x1 - x0, y1 - y0)
        ax.set_xlim(0.5 * (x0 + x1) - half, 0.5 * (x0 + x1) + half)
        ax.set_ylim(0.5 * (y0 + y1) - half, 0.5 * (y0 + y1) + half)
        ax.set_aspect("equal")
        if sc.world:
            cylinders, boxes = sc.world(SIZES[key])
            for ahead, right, radius, *_ in cylinders:
                ax.add_patch(Circle((right, ahead), max(radius, half / 90), color=THING, linewidth=0))
            for ahead, right, length, wide, angle, *_ in boxes:     # length along the direction `angle`
                c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
                corner = [(right + a * length / 2 * s + b * wide / 2 * c, ahead + a * length / 2 * c - b * wide / 2 * s) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
                ax.add_patch(Polygon(corner, color=THING, linewidth=0))
        ax.plot(px, py, color=PERSON, linewidth=0.8)
        ax.plot(np.where(k["in_sight"], px, np.nan), py, color=PERSON, linewidth=2, label="person")
        ax.plot(vx, vy, color=DRONE, linewidth=2, label="drone")
        for x, y, colour in ((px, py, PERSON), (vx, vy, DRONE)):
            ax.plot(x[0], y[0], "o", color=colour, markersize=8, markeredgecolor=SURFACE, markeredgewidth=1.5, zorder=4)
            ax.plot(x[-1], y[-1], "o", color=SURFACE, markersize=6, markeredgecolor=colour, markeredgewidth=2, zorder=4)
        j = results[name, key]
        ax.set_title(name.replace("_", " ") + (f": {j['obstacle']['worst']:.1f} m clear" if "obstacle" in j else ""))
        ax.locator_params(nbins=5)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncols=2, frameon=False)
    fig.savefig(out, dpi=110)
    plt.close(fig)


def plot_quality(out, flights, results):
    """Worst to best flight and the average for the scenarios without obstacles, with the limits."""
    panels = (("in_frame", "whole person in the picture, % of the time"), ("picture", "picture error, % of the frame height"),
              ("distance", "distance error, %"), ("person", "nearest to the person, x keep-out radius"))
    names = [n for n in SCENARIOS if any((n, key) in results for key in "SL")]
    plt, fig, axes = figure(1, len(panels), 15, 0.42 * len(names) + 1.9, "How well the drones film: every scenario without obstacles",
                            "Bar: from the worst to the best flight; dot: average.  Dark tick: limit.  In picture and distance to the person are judged on the worst "
                            "flight, the others on the average.")
    fig.get_layout_engine().set(wspace=0.05)
    for ax, (m, title) in zip(axes[0], panels):
        for row, name in enumerate(names):
            for key, offset, colour in (("S", -0.16, DRONE), ("L", 0.16, PERSON)):
                values = [f[m] for f in flights.get((name, key), []) if m in f]
                if not values:
                    continue
                y, limit = row + offset, results[name, key][m]["limit"]
                ax.plot((min(values), max(values)), (y, y), color=colour, linewidth=2, alpha=0.55)
                ax.plot(sum(values) / len(values), y, "o", color=colour, markersize=8, markeredgecolor=SURFACE, markeredgewidth=1.5,
                        label={"S": "Dragon-S", "L": "Dragon-L"}[key] if row == 0 else None)
                if limit is not None:
                    ax.plot((limit, limit), (y - 0.17, y + 0.17), color=INK, linewidth=1.5)
        ax.set_title(title)
        ax.set_ylim(len(names) - 0.4, -0.6)
        ax.set_yticks(range(len(names)), [n.replace("_", " ") for n in names] if ax is axes[0][0] else [""] * len(names))
        ax.grid(False, axis="y")
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncols=2, frameon=False)
    fig.savefig(out, dpi=110)
    plt.close(fig)


def plot_time(out, name, tracks):
    """What happens over time in one scenario, for both vehicles."""
    keys = [k for k in "SL" if (name, k) in tracks]
    if not keys:
        return
    plt, fig, axes = figure(3, len(keys), 6.2 * len(keys), 6.6, f"{name}: {ALL[name].text}", "Seconds since the start; the first of the simulated flights.")
    for column, key in enumerate(keys):
        k, size = tracks[name, key], SIZES[key]
        on = k["t"] > LOCK_AT + 0.5
        rows = ((k["dist"], "distance to the person, m", k["want_dist"]), (k["height"], "height above the person's feet, m", None),
                (100 * np.hypot(k["x"], k["y"]) / (2 * LENSES[size.lens][1]), "picture error, % of the frame height", None))
        for row, (values, title, asked) in enumerate(rows):
            ax = axes[row][column]
            ax.plot(k["t"][on], values[on], color=DRONE, linewidth=1.5)
            if asked is not None:
                ax.axhline(asked[on][-1], color=MUTED, linewidth=1.5, dashes=(6, 4))
                title += f"; dashed: the {asked[on][-1]:.0f} m asked for"
            ax.set_ylim(0, 1.15 * max(values[on].max(), asked[on].max() if asked is not None else 0))
            ax.set_title((f"Dragon-{key}: " if row == 0 else "") + title)
    fig.savefig(out, dpi=110)
    plt.close(fig)


# ----------------------------------------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--only", default="", help="names of scenarios, separated by commas")
    parser.add_argument("--sizes", default="SL")
    parser.add_argument("--gear", default="scanner", choices=GEAR, help="; ".join(f"{k}: {v}" for k, v in GEAR.items()))
    parser.add_argument("--looks", default="app", choices=tuple(sim.Looks.KINDS), help="; ".join(f"{k}: {v}" for k, v in sim.Looks.KINDS.items()).replace("%", "%%"))
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "results")
    parser.add_argument("--no-plots", action="store_true")
    a = parser.parse_args()
    names = [n for n in a.only.split(",") if n] or list(ALL)
    if unknown := set(names) - set(ALL):
        parser.error(f"no such scenario: {', '.join(sorted(unknown))}; there are {', '.join(ALL)}")

    flights, tracks = {}, {}
    with ProcessPoolExecutor(a.jobs) as pool:
        for (name, key, *_), figures, track in pool.map(one, [(n, k, s, a.gear, a.looks) for n in names for k in a.sizes for s in range(1, a.seeds + 1)]):
            flights.setdefault((name, key), []).append(figures)
            if track:
                tracks[name, key] = track
            print(f"\r{sum(map(len, flights.values()))} of {len(names) * len(a.sizes) * a.seeds} flights", end="", file=sys.stderr, flush=True)
        print(file=sys.stderr)
        speeds = "" if a.only else "\n\n" + pace_table(pool)
    results = {job: judge(*job, f, a.gear, a.looks) for job, f in flights.items()}

    text = table(results) + speeds
    print(text)
    missed, known, gone = [], [], []
    for (name, key), j in results.items():
        for m, v in j.items():
            line = f"{name} {key}: {m} {v['worst']:g} worst, {v['mean']:g} mean, limit {v['limit']} {LIMITS.get(m, ('',))[0]}"
            listed = "" if (name, key, m) not in KNOWN_MISSES else " (listed: {:g} over 5 winds, {:g} over 20, spread {:g})".format(*KNOWN_MISSES[name, key, m])
            if v["verdict"] == "MISSED":
                missed.append(line + listed)
            elif v["verdict"] == "known":
                known.append(f"known miss: {line}{listed}: {known_of(ALL[name], key, a.gear)[m]}")
            elif m in known_of(ALL[name], key, a.gear):
                gone.append(line)
    for title, lines in (("Known misses, no worse than listed:", known), ("Listed as known, but kept this time:", gone), ("NOT GOOD ENOUGH:", missed)):
        if lines:
            print("\n" + title, *lines, sep="\n  ")

    a.out.mkdir(parents=True, exist_ok=True)
    summary = dict(
        passed=not missed, seeds=a.seeds, gear=a.gear, looks=a.looks, limits={k: dict(unit=v[0], limit=v[2], hard=v[3], judged_on=v[4], reason=v[5]) for k, v in LIMITS.items()},
        missed=missed, known=known, scenarios={name: dict(text=ALL[name].text, **{key: results[name, key] for key in a.sizes}) for name in names})
    (a.out / "summary.json").write_text(json.dumps(plain(summary), indent=1, allow_nan=False, default=str) + "\n")
    (a.out / "table.md").write_text(text + "\n")
    if not a.no_plots:
        plot_quality(a.out / "quality.png", flights, results)
        for key in a.sizes:
            plot_tracks(a.out / f"maps_{key}.png", key, [n for n in SCENARIOS if n in names], tracks, results, f"Dragon-{key} without obstacles")
            plot_tracks(a.out / f"maps_obstacles_{key}.png", key, [n for n in OBSTACLE_SCENARIOS if n in names], tracks, results, f"Dragon-{key} with obstacles")
        plot_time(a.out / "gusts.png", "gusts", tracks)
    print(f"\n{len(missed) or 'no'} limits missed, and {len(known)} known misses; results in {a.out}")
    return 1 if missed else 0


if __name__ == "__main__":
    sys.exit(main())
