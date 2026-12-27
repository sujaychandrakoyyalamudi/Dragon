#!/usr/bin/env python3
"""Fly the bridge firmware against the real ArduCopter code. See RESULTS.md.

    python run_tests.py                 all tests, then write results.json and the tables in RESULTS.md
    python run_tests.py arming stop     only these
    python run_tests.py --list
    python run_tests.py --report        rebuild the tables from results.json

One simulator runs at a time (instance 60). Needs pymavlink, numpy, pyyaml, the SITL binary
(sim/setup_ardupilot.sh) and libdragon_link (see ../../CMakeLists.txt).
"""
import argparse
import hashlib
import json
import math
import re
import sys
import time

import numpy as np

from rig import BODY_RADIUS, HERE, Rig, SitlError, dl, flight_params, ml
from world import Lidar, Pillar, Plane, Tof, World, ceiling, wall

GUIDED, SMART_RTL, LAND = 4, 21, 9
SPEEDUP = 3             # simulated seconds per second; faster makes our answers late, see Rig.lag
OLDEST_MS = 110         # middle of the exposure to the bridge, worst case: half of 100 ms + 59 (../test_latency.c)
TESTS = {}


def test(fn):
    TESTS[fn.__name__] = fn
    return fn


class Checks:
    def __init__(self):
        self.rows = []

    def __call__(self, name, ok, detail):
        self.rows.append({"check": name, "pass": bool(ok), "detail": detail})
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


# ---- a: identities and the ground-station failsafe -----------------------------------------------

def silence(name, seconds=15, **state):
    """Hover, let the phone fall silent, and see when the flight controller notices."""
    timeout = state.pop("timeout", None)
    with Rig("s", World(), speedup=SPEEDUP, name="heartbeat",
             overrides={"FS_GCS_TIMEOUT": timeout} if timeout else None) as r:
        r.up_and_ready(4)
        r.hover(2)
        r.record_uart = True
        r.hover(2.5)
        for k, v in state.items():
            setattr(r, k, v)
        if state.get("only_heartbeats"):
            r.heartbeat = False
        frames = [(t, f) for t, f in r.uart_log if f[5] == 255 and f[7:10] == b"\0\0\0"]
        last_beat = (frames[-1][0] - r._offset) / 1000
        r.uart_log.clear()
        t0 = r.state.t
        step = (lambda h, s: h.send_velocity_yaw(0, 0, 0, yaw=0.0)) if state.get("only_heartbeats") else None
        r.run(seconds, on_step=step, until=lambda s: any("Failsafe" in x for x in r.texts(t0)))
        hit = [(t, x) for t, x in r.events if t >= t0 and "Failsafe" in x]
        r.run(1.5, on_step=step)
        own = [f for _, f in r.uart_log if f[6] == 196]
        out = {"case": name, "after_s": round(hit[0][0] - last_beat, 2) if hit else None,
               "text": hit[0][1] if hit else "", "mode": r.state.mode,
               "bridge_heartbeats": sum(f[7:10] == b"\0\0\0" for f in own),
               "bridge_obstacle_frames": sum(f[7:10] != b"\0\0\0" for f in own),
               "ids": sorted({(f[5], f[6]) for _, f in r.uart_log})}
        if hit and not timeout and name.startswith("phone"):
            home = r.run(60, until=lambda s: not s.armed)
            out["landed_m_from_home"] = round(math.hypot(r.state.t_n, r.state.t_e), 2) if home else None
        return out


@test
def heartbeat(check):
    timeout = flight_params("s")["FS_GCS_TIMEOUT"]
    rows = [silence("phone goes silent, bridge keeps talking", phone_on=False),
            silence("app still sends velocity commands but no heartbeats", only_heartbeats=True),
            silence("phone silent, monitor laptop (254) sends heartbeats", phone_on=False, laptop=True),
            silence("the whole bridge dies", bridge_on=False),
            silence("RULE BROKEN ON PURPOSE: a heartbeat with id 255 from the bridge", phone_on=False, fake_gcs=True)]
    for r in rows[:4]:
        check(r["case"], r["after_s"] is not None and timeout <= r["after_s"] <= timeout + 1.0 and r["mode"] != GUIDED,
              f"\"{r['text']}\" {r['after_s']} s after the last phone heartbeat (FS_GCS_TIMEOUT {timeout:g}), mode {r['mode']}")
    check("the bridge was talking all the while", rows[0]["bridge_heartbeats"] >= 3 and rows[0]["bridge_obstacle_frames"] >= 30,
          f"{rows[0]['bridge_heartbeats']} heartbeats and {rows[0]['bridge_obstacle_frames']} obstacle frames, "
          f"ids on the wire {rows[0]['ids']}")
    check("counter-test: with the rule broken the failsafe stays silent", rows[4]["after_s"] is None and rows[4]["mode"] == GUIDED,
          f"15 s without phone, mode still {rows[4]['mode']}")
    for t in (2, 5):
        r = silence(f"phone goes silent, FS_GCS_TIMEOUT {t}", phone_on=False, timeout=t)
        rows.append(r)
        check(r["case"], r["after_s"] is not None and t <= r["after_s"] <= t + 1.0, f"{r['after_s']} s")
    return rows


# ---- arming and the proximity "sign of life" -------------------------------------------------------

def try_to_arm(r):
    """(armed?, reasons given)"""
    t0 = r.state.t
    result = r.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 1, check=False)
    r.run(1.0)
    armed = r.state.armed
    if armed:
        r.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        r.run(2.0)
    return armed, result, sorted({x.split(": ", 1)[-1] for x in r.texts(t0) if "rm: " in x})


@test
def arming(check):
    world = World()
    with Rig("s", world, speedup=SPEEDUP, name="arming") as r:
        r.wait_ready()
        r.set_mode(GUIDED)
        r.run(2)
        up = r.reported("up")
        armed, _, why = try_to_arm(r)
        disarmed = r.state.t - 2.0
        r.run(5)
        late = [(round(t - disarmed, 1), x) for t, x in r.events if t >= disarmed and "Proximity" in x]
        print("    complaints after disarming (s, text):", late, flush=True)
        check("nothing in range anywhere: proximity healthy, arms", armed and r.health["healthy"] and up is None,
              f"healthy={r.health['healthy']}, armed={armed}, {why or 'no complaints'}")

        def until_unhealthy():
            t0 = r.state.t
            r.run(5, until=lambda s: not r.health["healthy"])
            return round(r.state.t - t0, 1)

        for label, switch in (("one of seven sensors dies on the ground (bridge holds back)", ("sensors_on", 0x7F & ~0x08, 0x7F)),
                              ("only the upward sensor dies on the ground", ("sensors_on", 0x3F, 0x7F)),
                              ("no obstacle frames at all", ("obstacles_on", False, True))):
            setattr(r, switch[0], switch[1])
            wait = until_unhealthy()
            armed, result, why = try_to_arm(r)
            check(label + ": refuses to arm", not armed and not r.health["healthy"] and any("PRX1" in x for x in why),
                  f"unhealthy after {wait} s, arm command result {result}, reason {why}")
            setattr(r, switch[0], switch[2])
            r.run(3)
            armed, _, why = try_to_arm(r)
            check("  back again: arms", armed and r.health["healthy"], f"healthy={r.health['healthy']}, armed={armed}")

        world.obstacles.append(wall(0, 0.45, half_width=0.15))      # a person's leg in front of the nose
        r.run(2)
        armed, _, why = try_to_arm(r)
        check("something 0.45 m in front: refuses to arm", not armed and any("Proximity" in x for x in why), f"{why}")
        world.obstacles.clear()
    return None


# ---- b: what ArduPilot makes of the grids -----------------------------------------------------------

def expected_sectors(r, yaw):
    """Distance per sector that a perfect sensor ring would find in ArduPilot's horizontal layer."""
    p = r.pose[0]
    out = {}
    for sector in range(8):
        az = np.radians(sector * 45 + np.linspace(-22.4, 22.4, 181)) + yaw
        el = np.radians(np.linspace(-14.9, 14.9, 25))
        a, e = np.meshgrid(az, el)
        rays = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), -np.sin(e)], -1).reshape(-1, 3)
        d = r.world.cast(p, rays).min()
        out[sector] = float(d) if d < 3.3 else None
    return out


@test
def accuracy(check):
    scenes = [("wall 1.5 m ahead", [wall(0, 1.5)]), ("wall 3.0 m ahead", [wall(0, 3.0)]),
              ("corner: 1.6 m and 2.2 m", [wall(0, 1.6), wall(90, 2.2)]),
              ("tree trunk 0.3 m thick, 2 m away", [Pillar(2.0, 0.0, 0.15)]),
              ("post 0.1 m thick, 2 m away", [Pillar(2.0, 0.0, 0.05)])]
    rows = []
    world = World()
    with Rig("s", world, speedup=SPEEDUP, name="accuracy") as r:
        r.up_and_ready(4)
        for label, things in scenes:
            errors, nearest_err, bearing_err, missed, sectors_wrong, n = [], [], [], 0, 0, 0
            world.obstacles[:] = things
            for yaw_deg in (0, 10, 30, 50, 90, 135, 200, 300):
                r.hover(4, yaw=math.radians(yaw_deg))
                for _ in range(12):
                    r.hover(0.35, yaw=math.radians(yaw_deg))
                    want = expected_sectors(r, r.true_yaw)
                    seen = {k: r.reported(k) for k in range(8)}
                    n += 1
                    for k in range(8):
                        if want[k] is not None and want[k] < 3.0 and seen[k] is not None:
                            errors.append(seen[k] - want[k])
                    near = min((k for k in want if want[k] is not None), key=want.get)
                    got = min((k for k in seen if seen[k] is not None), key=seen.get, default=None)
                    if got is None:
                        missed += 1
                        continue
                    nearest_err.append(seen[got] - want[near])
                    ties = [k for k in want if want[k] is not None and want[k] < want[near] + 0.15]
                    sectors_wrong += got not in ties
                    st = r.link.status(r.now)
                    true = min(things, key=lambda o: o.distance(r.pose[0]))
                    b = math.degrees(math.atan2(*(((true.p - r.pose[0][:2]) if isinstance(true, Pillar) else true.n[:2])[::-1])))
                    e = (st.nearest_deg - (b - math.degrees(r.true_yaw)) + 180) % 360 - 180
                    bearing_err.append(e)
            row = {"scene": label, "samples": n, "missed": missed, "wrong_sector": sectors_wrong,
                   "nearest_median_cm": round(100 * float(np.median(nearest_err)), 1),
                   "nearest_worst_cm": round(100 * max(nearest_err, key=abs), 1),
                   "sector_rms_cm": round(100 * float(np.sqrt(np.mean(np.square(errors)))), 1),
                   "bearing_worst_deg": round(max(bearing_err, key=abs), 1)}
            rows.append(row)
            print("   ", row, flush=True)
        good = [x for x in rows if "post" not in x["scene"]]
        check("nearest distance reported by ArduPilot", all(abs(x["nearest_worst_cm"]) <= 25 and x["missed"] == 0 for x in good),
              f"worst error {max((x['nearest_worst_cm'] for x in good), key=abs)} cm, median "
              f"{max((x['nearest_median_cm'] for x in good), key=abs)} cm, {sum(x['samples'] for x in good)} samples")
        check("in the right direction", all(x["wrong_sector"] == 0 for x in good),
              f"{sum(x['wrong_sector'] for x in good)} samples in a wrong 45 degree sector")
        ups = []
        for h in (1.2, 2.0, 3.0):
            world.obstacles[:] = [ceiling(4 + h)]
            r.hover(2)
            for _ in range(10):
                r.hover(0.35)
                ups.append((r.reported("up") or 99) - r.clear)
        check("upward distance: at most 5 cm too long, 25 cm too short", max(ups) < 0.05 and min(ups) > -0.25,
              f"error {100 * min(ups):.1f} to {100 * max(ups):+.1f} cm, median {100 * float(np.median(ups)):.1f} cm, {len(ups)} samples")
        world.obstacles.clear()
        r.hover(3)
        check("nothing there, nothing reported", all(r.reported(k) is None for k in list(range(8)) + ["up"]),
              f"{ {k: r.reported(k) for k in list(range(8)) + ['up']} }")
    return rows


# ---- c: stopping in front of a wall ------------------------------------------------------------------

def go_to(r, n, e, d, yaw=0.0, seconds=30):
    """Fly to a point with position targets and wait until it is reached and calm."""
    def step(h, s):
        h._mav.set_position_target_local_ned_send(int(s.t * 1000), 1, 1, ml.MAV_FRAME_LOCAL_NED, 0x9F8, n, e, d,
                                                  0, 0, 0, 0, 0, 0, yaw, 0)
    r.run(seconds, on_step=step, until=lambda s: math.dist((s.n, s.e, s.d), (n, e, d)) < 0.25 and r.speed() < 0.1)
    r.hover(1.0, yaw=yaw)


def approach(r, distance, speed, yaw=0.0, hold=5.0):
    """From rest at the origin, fly north at `speed` into a wall `distance` ahead and keep pushing."""
    r.min_clear = math.inf
    seen = {}

    def step(h, s):
        h.send_velocity_yaw(speed, 0, 0, yaw=yaw)
        if r.clear > r.reach_m + 0.3:
            seen["speed"] = s.t_vn
        return s.mode == GUIDED and r.clear > 0.02
    r.run(distance / speed + hold + 2, on_step=step)
    tail = [x[7] for x in r.track[-50:]]
    return {"speed": speed, "real_speed": round(seen.get("speed", 0), 2), "closest_m": round(r.min_clear, 2),
            "holds_at_m": round(float(np.mean(tail)), 2), "mode": r.state.mode}


def stop_series(drone, speeds, *, tof=None, lidar=None, lidar_configured=True, overrides=None, yaw_deg=0.0,
                repeats=1, seed=1, label="", obstacle=None):
    """Closest approach to the wall for each speed (worst of `repeats`)."""
    out = {}
    world = World()
    obstacle = obstacle or (lambda far: wall(0, far))
    with Rig(drone, world, tof=tof, lidar=lidar, lidar_configured=lidar_configured, overrides=overrides, seed=seed,
             speedup=SPEEDUP, name="stop") as r:
        r.up_and_ready(5)
        for speed in speeds:
            for _ in range(repeats):
                world.obstacles.clear()
                go_to(r, 0, 0, -5, yaw=math.radians(yaw_deg))
                far = r.reach_m + 2.5 + 3.2 * speed
                world.obstacles[:] = [obstacle(far)]
                a = approach(r, far, speed, yaw=math.radians(yaw_deg))
                if r.state.mode != GUIDED:
                    raise SitlError(f"left GUIDED: {r.texts()[-3:]}")
                every = out.get(speed, {}).get("closest_all_m", []) + [a["closest_m"]]
                if speed not in out or a["closest_m"] < out[speed]["closest_m"]:
                    out[speed] = a
                out[speed].update(runs=len(every), closest_all_m=every)
        lag = round(float(np.percentile(r.lag, 99)))
    limit = BODY_RADIUS[drone]
    for a in out.values():
        a["result"] = "HIT" if a["closest_m"] <= limit else "stopped"
    print(f"    {drone.upper()} {label or 'as configured'}: " +
          ", ".join(f"{s:g} m/s -> {a['closest_all_m']} m{'' if a['result'] == 'stopped' else ' HIT'}" for s, a in out.items()) +
          f"; lag {lag} ms", flush=True)
    return {"drone": drone, "label": label, "lag_p99_ms": lag, "runs": list(out.values())}


@test
def stop(check):
    rows = []
    for drone in "sl":
        rows += [stop_series(drone, (1, 2, 3, 4), repeats=3, label="nose first"),
                 stop_series(drone, (1, 2, 3, 4), repeats=2, yaw_deg=30, label="turned 30 deg (between two sensors)"),
                 stop_series(drone, (1, 2, 3, 4), repeats=2, tof=Tof(latency_ms=OLDEST_MS), label="every reading as old as the oldest")]
    for row in rows:
        for a in row["runs"]:
            if a["speed"] <= 3:
                check(f"{row['drone'].upper()} {row['label']}, {a['speed']} m/s", a["result"] == "stopped",
                      f"closest {a['closest_m']} m from the centre (body {BODY_RADIUS[row['drone']]:.2f} m), "
                      f"holds at {a['holds_at_m']} m, {a['runs']} runs")
    return rows


@test
def stop_reach(check):
    """Sunlight and dark surfaces shorten the sensors' range."""
    rows = []
    for drone in "sl":
        for reach in (3.5, 3.0, 2.5, 2.0, 1.5):
            row = stop_series(drone, (1, 1.5, 2, 2.5, 3, 4), tof=Tof(reach_m=reach), repeats=2, label=f"range {reach:g} m")
            row["reach_m"] = reach
            rows.append(row)
    return rows


@test
def stop_params(check):
    """One setting changed at a time, against the repository's parameter files."""
    rows = []
    for drone, speeds in (("s", (2, 3)), ("l", (2, 3))):
        rows.append(stop_series(drone, speeds, repeats=2, label="as configured"))
        for changes in ({"PRX_FILT": 0.25}, {"PRX_FILT": 1}, {"AVOID_ACCEL_MAX": 3}, {"PSC_NE_JERK": 5},
                        {"PRX_FILT": 0.25, "AVOID_ACCEL_MAX": 3, "PSC_NE_JERK": 5}):
            text = ", ".join(f"{k} {v:g}" for k, v in changes.items())
            rows.append(stop_series(drone, speeds, repeats=2, overrides=changes, label=text))
    return rows


# ---- the scanning LiDAR ----------------------------------------------------------------------------------

@test
def lidar_accuracy(check):
    """Far things only the LiDAR can see, and near ones together with the ring."""
    scenes = [("wall 8 m ahead", [wall(0, 8)], 0), ("trunk 0.3 m thick, 6 m away, 120 deg", [Pillar(-3.0, 5.196, 0.15)], 3),
              ("wall 9 m behind, trunk 1.5 m to the left", [wall(180, 9), Pillar(0, -1.5, 0.15)], 6)]
    rows = []
    for drone, make in (("l", Lidar), ("s", Lidar.ld19)):
        world = World()
        with Rig(drone, world, lidar=make(), speedup=SPEEDUP, name="lidar") as r:
            r.up_and_ready(5)
            for label, things, sector in scenes:
                world.obstacles[:] = things
                r.hover(4)
                errors, missed = [], 0
                for _ in range(20):
                    r.hover(0.35)
                    d = r.reported(sector)
                    want = min(t.distance(r.pose[0]) for t in things)
                    missed += d is None
                    if d is not None:
                        errors.append(d - want)
                rows.append({"drone": drone, "lidar": "STL-27L" if make is Lidar else "LD19", "scene": label, "samples": 20,
                             "missed": missed, "median_cm": round(100 * float(np.median(errors or [9])), 1),
                             "worst_cm": round(100 * max(errors or [9], key=abs), 1)})
                print("   ", rows[-1], flush=True)
    check("ArduPilot reports what the LiDAR sees, in the right sector", all(x["missed"] == 0 and -25 <= x["worst_cm"] <= 5 for x in rows),
          "worst errors: " + ", ".join(f"{x['worst_cm']} cm" for x in rows))
    return rows


@test
def lidar_stop(check):
    """A wall that the LiDAR sees from 10 m, far beyond the ring's reach."""
    rows = [stop_series("l", (2, 3, 4, 5, 6, 8), lidar=Lidar(reach_m=10), repeats=3, label="LiDAR, wall seen from 10 m"),
            stop_series("l", (3, 5, 8), lidar=Lidar(reach_m=20), repeats=2, label="LiDAR, wall seen from 20 m"),
            stop_series("l", (3, 5), lidar=Lidar(reach_m=10), repeats=2, label="LiDAR, trunk 0.3 m thick seen from 10 m",
                        obstacle=lambda far: Pillar(far + 0.15, 0, 0.15)),
            stop_series("s", (1, 2, 3, 4), lidar=Lidar(reach_m=10), repeats=3, label="LiDAR, wall seen from 10 m"),
            stop_series("s", (2, 4), lidar=Lidar.ld19(reach_m=6), repeats=2, label="LD19, wall seen from 6 m")]
    for row in rows:
        for a in row["runs"]:
            wanted_speed = 5 if row["drone"] == "l" else 4
            if a["speed"] <= wanted_speed:
                check(f"{row['drone'].upper()} {row['label']}, {a['speed']} m/s", a["result"] == "stopped",
                      f"closest {a['closest_m']} m, holds at {a['holds_at_m']} m, {a['runs']} runs")
    return rows


@test
def lidar_absent(check):
    """No LiDAR configured: whatever comes in on its serial port, the drone behaves as before."""
    rows = [stop_series("l", (1, 2), repeats=3, label="ring only"),
            stop_series("l", (1, 2), repeats=3, lidar=Lidar(), lidar_configured=False, label="ring; a LiDAR talks but is not configured")]
    a, b = ([x["closest_m"] for x in row["runs"]] for row in rows)
    check("LiDAR not configured: same closest distances", max(abs(x - y) for x, y in zip(a, b)) <= 0.12, f"{a} m and {b} m")
    return rows


@test
def lidar_noise(check):
    """Sunlight: false returns all round. Can the drone still move, and does it still stop?"""
    rows = []
    for name, make in (("STL-27L", Lidar), ("LD19", Lidar.ld19)):
        for share, dist in ((0.05, (0.2, 12.0)), (0.2, (0.2, 2.0))):
            for filtered in (True, False):
                cfg = dl.DragonLink("L").config()
                if not filtered:
                    cfg.lidar.bright = 1        # everything counts as real at once
                world = World()
                # Without the filter the drone does not even arm, so there the noise starts in the air.
                lidar = make(ghosts=share if filtered else 0.0, ghost_m=dist)
                with Rig("l", world, lidar=lidar, bridge_config=cfg, speedup=SPEEDUP, name="noise") as r:
                    r.up_and_ready(5)
                    lidar.ghosts = share
                    r.hover(2)
                    v = []
                    r.run(8, on_step=lambda h, s: (h.send_velocity_yaw(4.0, 0, 0, yaw=0.0), v.append(s.t_vn))[0])
                    row = {"lidar": name, "false_returns": share, "between_m": dist, "filter": filtered,
                           "reached_ms": round(max(v), 2), "mean_last_4s": round(float(np.mean(v[-80:])), 2)}
                    if filtered:
                        go_to(r, 0, 0, -5)
                        world.obstacles[:] = [wall(0, 24)]
                        row["closest_m"] = approach(r, 24, 4.0)["closest_m"]
                    rows.append(row)
                    print("   ", row, flush=True)
    good = [x for x in rows if x["filter"]]
    check("with false returns the drone still flies 4 m/s", all(x["mean_last_4s"] > 3.7 for x in good),
          ", ".join(f"{x['lidar']} {x['false_returns']:.0%}: {x['mean_last_4s']} m/s" for x in good))
    check("and still stops in front of a wall", all(x["closest_m"] > BODY_RADIUS["l"] for x in good),
          ", ".join(f"{x['closest_m']} m" for x in good))
    bad = [x for x in rows if not x["filter"]]
    check("counter-test: without the filter it can hardly move", all(x["mean_last_4s"] < 2 for x in bad),
          ", ".join(f"{x['lidar']} {x['false_returns']:.0%}: {x['mean_last_4s']} m/s" for x in bad))
    return rows


# ---- obstacle messages stop in flight -------------------------------------------------------------------

@test
def frames_stop(check):
    out = {}
    world = World()
    with Rig("s", world, speedup=SPEEDUP, name="frames_stop") as r:
        r.up_and_ready(5)
        # 1. open air, hovering
        r.hover(3)
        t0 = r.state.t
        r.obstacles_on = False
        r.hover(20, on_step=lambda h, s: out.setdefault("unhealthy_after_s", round(s.t - t0, 2)) and None
                if not r.health["healthy"] else None)
        texts = [x for x in r.texts(t0)]
        check("frames stop while hovering: ArduCopter does nothing by itself", r.state.mode == GUIDED and not texts,
              f"mode still {r.state.mode} after 20 s, messages {texts}")
        check("but reports it: proximity bit in SYS_STATUS turns unhealthy", out.get("unhealthy_after_s", 99) < 2,
              f"{out.get('unhealthy_after_s')} s after the last frame")
        out["mode"], out["texts"] = r.state.mode, texts
        r.obstacles_on = True
        # 2. held in front of a wall while the phone keeps commanding 1 m/s into it
        go_to(r, 0, 0, -5)
        world.obstacles[:] = [wall(0, 8)]
        a = approach(r, 8, 1.0, hold=4)
        out["held_at_m"] = a["holds_at_m"]
        t0 = r.state.t
        r.obstacles_on = False
        moved = {}

        def push(h, s):
            h.send_velocity_yaw(1.0, 0, 0, yaw=0.0)
            if r.clear < a["holds_at_m"] - 0.1:
                moved.setdefault("t", round(s.t - t0, 2))
            return r.clear > BODY_RADIUS["s"]
        r.run(8, on_step=push)
        out["moves_again_after_s"], out["hits_after_s"] = moved.get("t"), round(r.state.t - t0, 2) if r.clear <= 0.2 else None
        check("frames stop in front of a wall, phone keeps pushing: protection is gone", out["hits_after_s"] is not None,
              f"held at {a['holds_at_m']} m, moves on {out['moves_again_after_s']} s after the last frame, "
              f"reaches the wall after {out['hits_after_s']} s (expected behaviour of ArduCopter, the app must react)")
    return out


# ---- the sensor on top ------------------------------------------------------------------------------------

@test
def ceiling_test(check):
    rows = []
    for top_faces in (False, True):
        world = World()
        cfg = dl.DragonLink("S").config()
        if top_faces:
            cfg.mount[6].flags |= dl.MOUNT_FACES
        with Rig("s", world, speedup=SPEEDUP, name="ceiling", bridge_config=cfg) as r:
            r.up_and_ready(3)
            for gap in (1.2, 1.5, 2.0, 2.5, 3.0):
                world.obstacles.clear()
                go_to(r, 0, 0, -3)
                world.obstacles[:] = [ceiling(3 + gap)]
                r.hover(3)
                n0, v = r.state.t_n, []
                r.run(5, on_step=lambda h, s: (h.send_velocity_yaw(1.0, 0, 0, yaw=0.0), v.append(s.t_vn))[0])
                rows.append({"top_sensor": "up + faces" if top_faces else "up only", "gap_m": gap,
                             "reached_ms": round(max(v), 2), "moved_m": round(r.state.t_n - n0, 2)})
            if not top_faces:
                world.obstacles.clear()
                go_to(r, 0, 0, -3)
                world.obstacles[:] = [ceiling(9)]
                r.min_clear = math.inf
                r.run(12, on_step=lambda h, s: h.send_velocity_yaw(0, 0, -2.0, yaw=0.0))
                rows.append({"climb_ms": 2.0, "closest_m": round(r.min_clear, 2), "holds_at_m": round(r.clear, 2)})
                check("climbing at 2 m/s towards a ceiling: stops below it", r.min_clear > 0.5,
                      f"closest {r.min_clear:.2f} m, holds at {r.clear:.2f} m (AVOID_MARGIN {flight_params('s')['AVOID_MARGIN']:g})")
    up_only = [x for x in rows if x.get("top_sensor") == "up only"]
    check("flies sideways at 1 m/s under a ceiling", all(x["reached_ms"] > 0.9 for x in up_only),
          "speed reached: " + ", ".join(f"{x['reached_ms']} m/s with {x['gap_m']} m above" for x in up_only))
    return rows


# ---- the ground ---------------------------------------------------------------------------------------------

@test
def ground(check):
    rows = []
    for drone in "sl":
        for ignore in (1, 0):
            with Rig(drone, World(), speedup=SPEEDUP, name="ground", overrides={"PRX_IGN_GND": ignore}) as r:
                r.up_and_ready(2.5)
                for height in (2.5, 1.5, 1.0, 0.7):
                    go_to(r, 0, 0, -height)
                    d0, v = r.state.t_d, []
                    r.run(5, on_step=lambda h, s: (h.send_velocity_yaw(1.0, 0, 0, yaw=0.0), v.append(s.t_vn))[0])
                    rows.append({"drone": drone, "PRX_IGN_GND": ignore, "height_m": height, "reached_ms": round(max(v), 2),
                                 "height_change_m": round(d0 - r.state.t_d, 2)})
    ok = [x for x in rows if x["PRX_IGN_GND"] == 1]
    check("low over flat ground at 1 m/s: the ground does not brake the drone", all(x["reached_ms"] > 0.9 for x in ok),
          "; ".join(f"{x['drone'].upper()} {x['height_m']} m: {x['reached_ms']} m/s" for x in ok))
    return rows


# ---- d: position target behind an obstacle ---------------------------------------------------------------------

OA = {"OA_TYPE": 1, "GUID_OPTIONS": 64}


def pass_obstacle(drone, things, goal_n, overrides, label, seconds=60, slow=None, lidar=None, every_s=None):
    """One position target 20 m ahead, repeated every `every_s` seconds or sent only once."""
    params = dict(overrides)
    if slow:
        params["WP_SPD"] = slow
    world = World(list(things))
    with Rig(drone, world, lidar=lidar, speedup=SPEEDUP, name="pillar", overrides=params) as r:
        r.up_and_ready(4)
        r.hover(2)
        r.min_clear = math.inf
        t0 = r.state.t
        track0 = len(r.track)

        sent = []

        def step(h, s):
            if not sent or every_s is not None and s.t - sent[-1] >= every_s:
                sent.append(s.t)
                h._mav.set_position_target_local_ned_send(int(s.t * 1000), 1, 1, ml.MAV_FRAME_LOCAL_NED, 0xDF8, goal_n, 0, -4,
                                                          0, 0, 0, 0, 0, 0, 0, 0)
        arrived = r.run(seconds, on_step=step, until=lambda s: math.hypot(s.t_n - goal_n, s.t_e) < 0.5 and r.speed() < 0.3)
        path = np.array([x[1:3] for x in r.track[track0:]])
        length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        out = {"drone": drone, "label": label, "speed": r.get_param("WP_SPD"), "target_every_s": every_s, "arrived": arrived,
               "seconds": round(r.state.t - t0, 1), "closest_m": round(r.min_clear, 2),
               "hit": bool(r.min_clear <= BODY_RADIUS[drone]), "path_m": round(length, 1),
               "sideways_m": round(float(np.abs(path[:, 1]).max()), 1),
               "stopped_at_m": None if arrived else round(goal_n - r.state.t_n, 1), "mode": r.state.mode}
        print("   ", out, flush=True)
        return out


@test
def around(check):
    """A position target 20 m ahead with something in between ("come back to me")."""
    tree = ("tree 0.5 m thick", [Pillar(10, 0.05, 0.25)])
    broad = ("wall 8 m wide", [Plane((1, 0, 0), 10, centre=(10, 0.1, 0), half_width=4.0)])
    ring, far = ("ring", None), ("LiDAR seeing 10 m", 10)
    rows = []
    for drone, margin in (("s", 1.0), ("l", 1.6)):
        tight = {**OA, "OA_MARGIN_MAX": margin}
        for (what, things), (eyes, reach), params, name, speed, every in (
                (tree, ring, {}, "as configured (OA_TYPE 0)", 2, None),
                (tree, ring, OA, "BendyRuler", 2, None),
                (tree, ring, OA, "BendyRuler", 4, None),
                (tree, ring, tight, f"BendyRuler, OA_MARGIN_MAX {margin}", 2, None),
                (broad, ring, OA, "BendyRuler", 2, None),
                (broad, ring, tight, f"BendyRuler, OA_MARGIN_MAX {margin}", 2, None),
                (tree, far, OA, "BendyRuler", 2, None),
                (tree, far, OA, "BendyRuler", 4, None),
                (tree, far, tight, f"BendyRuler, OA_MARGIN_MAX {margin}", 4, None),
                (broad, far, OA, "BendyRuler", 4, None),
                (broad, far, tight, f"BendyRuler, OA_MARGIN_MAX {margin}", 4, None),
                (tree, far, OA, "BendyRuler, target repeated every second", 2, 1.0),
                (tree, far, OA, "BendyRuler, target repeated 20 times per second", 2, 0.05)):
            rows.append(pass_obstacle(drone, things, 20, params, f"{what}; {eyes}; {name}", slow=speed, every_s=every,
                                      lidar=Lidar(reach_m=reach) if reach else None))
    plain = [x for x in rows if "tree" in x["label"] and "BendyRuler" in x["label"] and x["target_every_s"] is None and x["speed"] == 2]
    check("BendyRuler flies round a tree at 2 m/s when the target is sent once", all(x["arrived"] and not x["hit"] for x in plain),
          "; ".join(f"{x['drone'].upper()} closest {x['closest_m']} m, {x['seconds']} s" for x in plain))
    return rows


# ---- report -----------------------------------------------------------------------------------------------------

RELEVANT = ("AVOID_", "PRX", "OA_", "WP_", "PSC_NE_JERK", "FS_GCS_", "MAV_", "GUID_", "RNGFND1_", "FENCE_")


def settings():
    """The flight controller settings these tests depend on, and a short name for this set."""
    used = {d: {k: v for k, v in sorted(flight_params(d).items()) if k.startswith(RELEVANT)} for d in "sl"}
    return hashlib.sha256(json.dumps(used).encode()).hexdigest()[:8], used


def table(head, rows):
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    return "\n".join(lines + ["| " + " | ".join(str(c) for c in row) + " |" for row in rows])


def stop_table(rows):
    """Closest distances, the worst of all runs of a case."""
    speeds = sorted({a["speed"] for r in rows for a in r["runs"]})
    out = []
    for r in rows:
        by_speed = {a["speed"]: a for a in r["runs"]}
        cells = ["" if v not in by_speed else "**hit**" if by_speed[v]["result"] == "HIT" else f"{by_speed[v]['closest_m']:.2f}"
                 for v in speeds]
        out.append([r["drone"].upper(), r["label"] or "as configured", *cells, r["lag_p99_ms"]])
    return table(["Drone", "Case", *(f"{v:g} m/s" for v in speeds), "lag, ms"], out)


def tables(tests):
    """Markdown for every block that RESULTS.md marks with <!-- name -->."""
    data = {k: v["data"] for k, v in tests.items()}
    out = {"checks": table(["Test", "Check", "Result", "Numbers"],
                           [[name, c["check"].strip(), "pass" if c["pass"] else "**FAIL**", c["detail"].replace("|", "/")]
                            for name in TESTS if name in tests for c in tests[name]["checks"]])}
    for name in ("stop", "stop_reach", "stop_params", "lidar_stop", "lidar_absent"):
        if data.get(name):
            out[name] = stop_table(data[name])
    if data.get("heartbeat"):
        out["heartbeat"] = table(["Case", "Failsafe after", "Text", "Mode then"],
                                 [[x["case"], "never" if x["after_s"] is None else f"{x['after_s']} s", x["text"], x["mode"]]
                                  for x in data["heartbeat"]])
    if data.get("lidar_noise"):
        out["lidar_noise"] = table(["LiDAR", "False returns", "Between", "Filter", "Speed reached", "Closest to a wall"],
                                   [[x["lidar"], f"{x['false_returns']:.0%}", "{:g} and {:g} m".format(*x["between_m"]),
                                     "on" if x["filter"] else "off", f"{x['mean_last_4s']} m/s",
                                     f"{x['closest_m']} m" if "closest_m" in x else ""] for x in data["lidar_noise"]])
    if data.get("around"):
        out["around"] = table(["Drone", "Case", "Speed", "Arrived", "Closest", "Way flown"],
                              [[x["drone"].upper(), x["label"], f"{x['speed']:g} m/s", f"{x['seconds']} s" if x["arrived"] else "no",
                                "**hit**" if x["hit"] else f"{x['closest_m']} m", f"{x['path_m']} m"] for x in data["around"]])
    return out


def write_report(tests):
    path = HERE / "RESULTS.md"
    text = path.read_text()
    for name, block in tables(tests).items():
        text = re.sub(rf"(<!-- {name} -->\n).*?(<!-- end -->)", lambda m: m.group(1) + block + "\n" + m.group(2), text, flags=re.S)
    path.write_text(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tests", nargs="*")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--report", action="store_true")
    args = ap.parse_args()
    if args.list:
        print("\n".join(TESTS))
        return 0
    path = HERE / "results.json"
    stored = json.loads(path.read_text()) if path.exists() else {"settings": {}, "tests": {}}
    results = stored["tests"]
    failed = 0
    if not args.report:
        key, used = settings()
        stored["settings"][key] = used
        for name in args.tests or TESTS:
            print(name, flush=True)
            t0 = time.time()
            check = Checks()
            try:
                data = TESTS[name](check)
            except SitlError as err:
                check(name, False, f"simulation error: {err}")
                data = None
            results[name] = {"checks": check.rows, "data": data, "date": time.strftime("%Y-%m-%d"),
                             "wall_s": round(time.time() - t0), "settings": key}
            stored["settings"] = {k: v for k, v in stored["settings"].items() if any(r["settings"] == k for r in results.values())}
            failed += sum(not c["pass"] for c in check.rows)
            path.write_text(json.dumps(stored, indent=1) + "\n")
    if args.report or not args.tests:
        write_report(results)
    total = sum(len(r["checks"]) for r in results.values())
    bad = sum(not c["pass"] for r in results.values() for c in r["checks"])
    print(f"{total - bad}/{total} checks passed; details in {path}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
