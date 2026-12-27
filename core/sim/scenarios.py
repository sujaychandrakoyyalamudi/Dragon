"""Scenarios and the closed loop: vehicle + cradle + camera + detector + distance sensors + links + autonomy core.

fly(scenario, size, vehicle) works with vehicle.PointMass or with an armed sim/harness.Harness that
hovers at the start height: people are placed relative to where the vehicle is and looks.
"""
from __future__ import annotations

import math
import random
import sys
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))
import dragon_core as dc  # noqa: E402
from vehicle import DRAGON_L, DRAGON_S  # noqa: E402
from world import LENSES, Cradle, Depth, Detector, Obstacles, Person, Ring, Scanner, camera_pose, in_sight, true_box  # noqa: E402

CONTROL_DT = 0.05
LOCK_AT = 1.0           # s, when the user taps on himself
D = math.radians


@dataclass(frozen=True)
class Size:
    """What differs between the two vehicles.  Distances and heights are the shot the scenario asks for."""
    key: str
    config: int
    frame: object
    lens: str
    distance: float
    height: float
    breeze: tuple           # mean wind, turbulence in normal scenarios
    run: float              # speed of the runner
    sensors: tuple          # distance sensors on board: "ring", "scan" (scanning LiDAR), "depth" (the phone's)
    keep: float             # m, what the core keeps between the vehicle's centre and an obstacle
    gale: tuple             # mean wind, turbulence, gust peak in the wind scenario (design limits of the vehicle)


S = Size("S", dc.VEHICLE_S, DRAGON_S, "0.5x", 5.0, 2.5, (3, 0.2), 2.8, ("ring",), 1.3, (8, 0.18, 4))
L = Size("L", dc.VEHICLE_L, DRAGON_L, "1x", 14.0, 5.0, (6, 0.2), 3.8, ("ring", "scan"), 2.3, (15, 0.18, 5))
SIZES = {"S": S, "L": L}


@dataclass(frozen=True)
class Scenario:
    name: str
    text: str
    seconds: float
    path: tuple                         # subject: ((t, (speed, heading deg)), ...); heading 0 = away from the vehicle's start
    shot: dict = field(default_factory=dict)        # arguments of dragon_core.shot; distances in shares of Size.distance/height
    start: tuple = (1.0, 1.0)           # distance and height at the start, in shares of the shot's
    slope: float = 0.0                  # rise per metre walked in the direction 0
    posture: tuple = ((0, "stand"),)
    weave: float = 0.0
    hidden: tuple = ()                  # ((from, to), ...) subject behind a tree
    passers: tuple = ()                 # ((time, offset n, offset e, speed, heading), ...) relative to the subject at that time
    appearance: bool = False
    windy: bool = False
    miss: float = 0.05
    settle: float = 8.0                 # s after the lock before framing is judged
    hard: bool = False                  # runner, gale ...: wider limits for framing
    lost: bool = False                  # the subject never comes back; judged on what the drone does then
    # Obstacles, for a size: (cylinders, boxes) as in world.Obstacles, but x ahead and y to the right of where the person starts.
    world: Callable | None = None
    sensors: tuple | None = None        # other distance sensors than the vehicle's usual ones
    shade: bool = False                 # the ring sees 3.5 m instead of 2.5 m
    actions: tuple = ()                 # ((time after the lock, "return" | "hold" | "shot" | "next" | "plan"), ...)
    plan: Callable | None = None        # size -> (items, way-points as x ahead, y right, height above the start)
    limits: dict = field(default_factory=dict)      # changed fields of dr_config or dr_limits
    needs: dict = field(default_factory=dict)       # extra or changed thresholds, with the reason next to them


WALK = 1.4
RUN = -1.0      # stands for Size.run: Dragon-S is limited to 4 m/s and cannot follow a fast runner
SCENARIOS = {s.name: s for s in (
    Scenario("follow", "from behind on a winding path, a 4 s stop and a 90 deg turn", 70, ((0, (0, 0)), (3, (WALK, 0)), (30, (0, 0)), (34, (WALK, 0)), (48, (WALK, 90))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), weave=0.5),
    Scenario("orbit", "around a person who strolls slowly", 60, ((0, (0, 0)), (20, (0.5, 60)), (40, (0, 60))),
             dict(azimuth_ref=dc.AZ_WORLD, distance=1, height=1, azimuth_rate=1)),
    Scenario("dronie", "pull back and up for 8 s", 32, ((0, (0, 0)),),
             dict(azimuth_ref=dc.AZ_FREE, distance_rate=1, height_rate=1, duration=8), start=(0.8, 0.7), settle=0.0),
    Scenario("tripod", "vehicle holds, person walks past, away and then straight at the drone", 60,
             ((0, (0, 0)), (3, (1.2, 90)), (9, (1.2, 270)), (21, (1.2, 90)), (27, (1.2, 180)), (45, (0, 180))), dict(hold=1), settle=2.0),
    Scenario("uphill", "hike up a 30 % slope with switchbacks, drone behind", 70,
             ((0, (0, 40)), (3, (0.9, 40)), (22, (0.9, -40)), (42, (0.9, 40)), (60, (0, 40))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), slope=0.3),
    Scenario("lead_uphill", "same slope, drone flies ahead of the hiker with the hill rising behind it", 50, ((0, (0, 0)), (3, (0.9, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=0.6, azimuth=0.0), start=(1.0, 1.6), slope=0.3, settle=16.0,
             needs=dict(height_rms=None)),      # ground clearance is meant to override the height that was asked for
    Scenario("runner", "S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back", 48, ((0, (0, 0)), (3, (RUN, 0)), (15, (0, 0)), (19, (RUN, 100)), (32, (RUN, 280))),
             dict(azimuth_ref=dc.AZ_FREE, distance=1.2, height=1.2), weave=0.3, hard=True),
    Scenario("occlusion", "hidden for 1 s, 2 s and 5 s while walking", 60, ((0, (0, 0)), (3, (WALK, 20))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=1, azimuth=math.pi), hidden=((14, 15), (24, 26), (38, 43)),
             needs=dict(in_frame=0.95)),        # 5 s out of sight: the drone stops by design and has to catch up
    Scenario("crossing", "three passers-by walk between the camera and the subject, no appearance score", 50, ((0, (0, 0)), (3, (0.8, 0)), (30, (0, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=0.8, azimuth=math.pi),
             passers=((9, -1.2, -7.0, 1.4, 90), (18, -1.5, 8.0, 1.3, 270), (32, -1.1, -7.0, 1.1, 90))),
    Scenario("gusts", "follow in the vehicle's design wind with turbulence and gusts", 70, ((0, (0, 0)), (3, (WALK, 0)), (35, (WALK, 60))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.2, height=1, azimuth=math.pi), windy=True, hard=True),
    Scenario("posing", "stands, lifts the arms, sits down, crouches", 55, ((0, (0, 0)),),
             dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), posture=((0, "stand"), (12, "arms"), (20, "stand"), (24, "sit"), (36, "stand"), (40, "crouch"), (48, "stand"))),
    Scenario("vanish", "walks behind a building and does not come back", 45, ((0, (0, 0)), (3, (WALK, 30))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), hidden=((15, 99),), lost=True),
)}




# ------------------------------------------------------------------------------------- scenarios with obstacles

def by(size: Size, small, large):
    return small if size.key == "S" else large


def tree_row(size):
    """Trunks left and right of the path in turn.  The person fits between them, the drone has to weave."""
    gap, side = by(size, (6, 1.0), (13, 1.6))
    return [(5 + gap * k, side * (-1) ** k, 0.2, 0, 9) for k in range(8)], []


def wall_behind(size):
    return [], [(-by(size, 20, 38), 0, 60, 0.4, 90, 0, 12)]


def pillar(size):
    return by(size, [(-5.5, 0.65, 0.5, 0, 8)], [(-15, 1.3, 1.0, 0, 15)]), []


def building(size):
    """A block to the right of the path; the person turns right behind it."""
    return [], [(16, by(size, 11.8, 14), 20, 20, 0, 0, 10)]


def fence(points, step, height):
    """Thin posts along a line of points: nothing can pass, but one can see through."""
    out = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = round(math.hypot(x1 - x0, y1 - y0) / step)
        out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, 0.04, 0, height) for k in range(n)]
    return out


def trap(size):
    """Three sides of a fence, open towards the drone."""
    x, y, l, h = by(size, (-5.5, 3.5, 5, 4), (-14, 6, 10, 9))
    return fence([(x - l, -y), (x, -y), (x, y), (x - l, y)], 0.4, h), []


def cage(size):
    x, y, l, h = by(size, (-5.5, 3.5, 7, 9), (-14, 6, 18, 70))
    return fence([(x - l, -y), (x, -y), (x, y), (x - l, y), (x - l, -y)], 0.4, h), []


def hedge(size):
    return [], [(-by(size, 7.0, 17), 0, 80, 0.8, 90, 0, by(size, 1.8, 3.0))]


def poles_and_wall(size):
    poles = [(18 + 16 * k, (2.6, -2.2, 3.2, -2.8)[k % 4], 0.12, 0, 8) for k in range(16)]
    return poles, [(130, -7.5, 90, 0.4, 0, 0, 6)]


def branch(size):
    """A bough across the path at flight level."""
    h = size.height
    return [(45, 5, 0.3, 0, 12)], [(45, 1, 8, 0.12, 90, h - 0.06, h + 0.06)]


def film(size):
    """Dronie, half an orbit, a flight past five way-points, and back."""
    r = by(size, 1, 2.2)
    orbit = dc.shot(dc.AZ_WORLD, distance=size.distance, height=size.height, azimuth_rate=by(size, D(14), D(8)))
    dronie = dc.shot(dc.AZ_FREE, distance_rate=by(size, 0.8, 2.5), height_rate=by(size, 0.4, 1.2), duration=6)
    path = [(-6 * r, 6 * r, 3 * r), (0, 9 * r, 4 * r), (8 * r, 6 * r, 4 * r), (9 * r, -4 * r, 3 * r), (0, -8 * r, 2.5 * r)]
    return [dc.item(dc.ITEM_SHOT, dronie, tag=1, duration=8), dc.item(dc.ITEM_SHOT, orbit, tag=2, duration=12),
            dc.item(dc.ITEM_PATH, tag=3, path_first=0, path_count=5, speed=by(size, 2, 4), aim=dc.AIM_SUBJECT), dc.item(dc.ITEM_RETURN, tag=4)], path


def lost_film(size):
    follow = dc.shot(dc.AZ_COURSE, distance=size.distance, height=size.height, azimuth=math.pi)
    return [dc.item(dc.ITEM_SHOT, dc.shot(dc.AZ_FREE, hold=1), tag=1, duration=12), dc.item(dc.ITEM_SHOT, follow, tag=2, duration=60)], []


FOLLOW = dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi)
HOLD = dict(hold=1)
ROUND_THE_CORNER = ((0, (0, 0)), (2, (WALK, 0)), (22, (WALK, 90)), (31, (0, 90)))
OBSTACLE_SCENARIOS = {s.name: s for s in (
    Scenario("trees", "follow along a path with trunks on alternating sides", 60, ((0, (0, 0)), (3, (1.1, 0)), (48, (0, 0))), FOLLOW, world=tree_row),
    Scenario("wall_behind", "drone leads, flying backwards into a wall; the person stops in front of it", 45,
             ((0, (0, 180)), (3, (1.0, 180)), (18, (0, 180))), dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=0.0), world=wall_behind),
    Scenario("pillar", "come back with a pillar in the way", 45, ((0, (0, 0)),), HOLD, start=(2.1, 1.2), world=pillar, actions=((3, "return"),)),
    Scenario("corner", "person walks round a building and is lost; come back", 80, ROUND_THE_CORNER, HOLD, world=building, actions=((29, "return"),)),
    Scenario("trap", "come back out of a dead end", 90, ((0, (0, 0)),), HOLD, start=(1.7, 1.0), world=trap, actions=((3, "return"),)),
    Scenario("cage", "come back out of a closed cage: impossible", 60, ((0, (0, 0)),), HOLD, start=(1.8, 1.0), world=cage, actions=((3, "return"),),
             limits=dict(max_height=8.0)),
    Scenario("hedge", "come back over a long hedge", 60, ((0, (0, 0)),), HOLD, start=(2.1, 1.0), world=hedge, actions=((3, "return"),)),
    Scenario("film", "flight plan: dronie, half an orbit, five way-points, return", 110, ((0, (0, 0)), (12, (0.4, 60)), (30, (0, 60))), HOLD, plan=film,
             actions=((2, "plan"),)),
    Scenario("lost_film", "person walks behind a building during a shot of the plan", 90, ROUND_THE_CORNER, HOLD, plan=lost_film, world=building, actions=((2, "plan"),),
             hidden=((25, 42),)),
    Scenario("poles_run", "follow a runner past poles and along a wall", 50, ((0, (0, 0)), (3, (5.0, 0)), (40, (0, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=1, azimuth=math.pi), world=poles_and_wall, hard=True, limits=dict(scan_range=10.0)),
)}


def shot_for(sc: Scenario, size: Size) -> dc.Shot:
    a = dict(sc.shot)
    for key, unit in (("distance", size.distance), ("height", size.height)):
        if key in a:
            a[key] *= unit
    if "azimuth_rate" in a:
        a["azimuth_rate"] = D(14) if size.key == "S" else D(8)      # 26 s and 45 s for a full circle
    if "distance_rate" in a:
        a["distance_rate"], a["height_rate"] = (0.8, 0.5) if size.key == "S" else (2.5, 1.5)
    return dc.shot(**a)


def fly(sc: Scenario, size: Size, vehicle, seed: int = 1, config: dc.Config | None = None) -> dict:
    """Run a scenario.  Returns columns sampled at 20 Hz; everything about people and distances is truth."""
    rng = random.Random(seed * 7919 + 17)
    noise = np.random.default_rng(seed)
    cfg = config or dc.vehicle_config(size.config)
    cfg.limits.max_radius_from_home = 300      # open country: the app moves the flight controller's fence along
    core = dc.Core(cfg)
    shot, lens = shot_for(sc, size), LENSES[size.lens]
    d0 = (shot.distance if math.isfinite(shot.distance) else size.distance) * sc.start[0]
    h0 = (shot.height if math.isfinite(shot.height) else size.height) * sc.start[1]
    dt, s = vehicle.dt, vehicle.state
    t0, yaw0 = s.t, s.t_yaw
    cy, sy = math.cos(yaw0), math.sin(yaw0)
    origin = (s.t_n + d0 * cy, s.t_e + d0 * sy)
    base = -s.t_d - h0          # height of the ground where the person starts

    def terrain(n, e):
        return base + sc.slope * ((n - origin[0]) * cy + (e - origin[1]) * sy)

    def place(x, y):
        return origin[0] + x * cy - y * sy, origin[1] + x * sy + y * cy

    cylinders, boxes = sc.world(size) if sc.world else ((), ())
    obstacles = Obstacles([(*place(x, y), r, terrain(*place(x, y)) + low, terrain(*place(x, y)) + high) for x, y, r, low, high in cylinders],
                          [(*place(x, y), l, w, a + math.degrees(yaw0), terrain(*place(x, y)) + low, terrain(*place(x, y)) + high) for x, y, l, w, a, low, high in boxes],
                          (base - sc.slope * (origin[0] * cy + origin[1] * sy), sc.slope * cy, sc.slope * sy))
    fitted = (sc.sensors or size.sensors) if sc.world or sc.sensors else ()
    ring = Ring(noise, 3.5 if sc.shade else 2.5) if "ring" in fitted else None
    scanner = Scanner(noise) if "scan" in fitted else None
    depth = Depth(noise) if "depth" in fitted else None
    cfg.scan_range = 8.0 if scanner else 0.0    # what the app tells the core about this sensor
    if sc.shade:
        cfg.sense_range = 3.5
    for key, value in sc.limits.items():
        setattr(cfg if hasattr(cfg, key) else cfg.limits, key, value)
    core.set_config(cfg)
    sensor_latency = noise.uniform(0.05, 0.12)
    actions = sorted(sc.actions)

    def act(what, t):
        if what == "plan":
            items, points = sc.plan(size)
            datum = s.n - s.t_n, s.e - s.t_e, s.d - s.t_d       # the app knows places in the autopilot's coordinates
            assert core.set_plan(items, [(*(a + b for a, b in zip(place(x, y), datum)), -(base + h) + datum[2]) for x, y, h in points]) == 0
            core.plan_start(t)
        elif what == "next":
            core.plan_next()
        else:
            core.set_mode({"shot": dc.MODE_SHOT, "return": dc.MODE_RETURN, "hold": dc.MODE_HOLD}[what])

    def above():
        """Height above what is under the vehicle: the ground, or a roof.  The rangefinder sees it."""
        if not obstacles:
            return -s.t_d - terrain(s.t_n, s.t_e)
        return float(obstacles.cast((s.t_n, s.t_e, s.t_d), np.array([[0.0, 0.0, 1.0]]), 200, ground=True)[0])

    def world_path(path):
        return [(t, (size.run if v == RUN else v, h + math.degrees(yaw0))) for t, (v, h) in path]

    people = [Person(origin, world_path(sc.path), terrain, height=rng.gauss(1.76, 0.03), posture=sc.posture, posture_time=rng.uniform(0.6, 2.5), weave=sc.weave)]
    waiting = sorted(sc.passers)
    detector = Detector(rng, lens, sc.miss, sc.appearance)
    cradle = Cradle(rng, (cfg.limits.cam_elevation_min, cfg.limits.cam_elevation_max))
    fps = rng.choice((15, 20, 30))
    latency = rng.uniform(0.06, 0.14)
    clock_error = rng.gauss(0, 0.01)        # telemetry against video time stamps
    imu_bias = (rng.gauss(0, D(0.4)), rng.gauss(0, D(0.4)))
    to_core: deque = deque()                # (arrival, call) in order of arrival per kind
    frames: deque = deque()
    commands: deque = deque()
    elevation_cmd = -0.2
    due = dict(frame=0.0, telemetry=0.0, imu=0.0, control=0.0, ring=0.0, depth=0.03)
    locked = False
    associated = -1
    log: dict[str, list] = {k: [] for k in (
        "t status dist height want_dist want_height x y inside visible true_n true_e veh_n veh_e est_n est_e est_sigma acc agl roll tilt "
        "yaw_rate speed flags wrong range_err vel_err valid cmd_n cmd_e cmd_up image_h est_vn est_ve est_h clear mode item phase events eta stored").split()}
    ref = dict(dist=None, height=None, t=0.0)
    last_cmd = (0.0, 0.0, 0.0)
    clear = math.inf        # smallest distance to an obstacle since the last row

    while (t := vehicle.state.t - t0) < sc.seconds:
        s = vehicle.step()
        t = s.t - t0
        for p in people:
            p.step(t, dt)
        while waiting and t >= waiting[0][0]:
            _, dn, de, speed, heading = waiting.pop(0)
            q = people[0]
            people.append(Person((q.n + dn * cy - de * sy, q.e + dn * sy + de * cy), world_path(((0, (speed, heading)),)), terrain, height=rng.gauss(1.72, 0.08)))
        while commands and commands[0][0] <= t:
            _, elevation_cmd, v, yaw_rate = commands.popleft()
            vehicle.send_velocity_yaw(*v, yaw_rate=yaw_rate)
        tilt = cradle.step(t, dt, elevation_cmd, s.t_pitch)
        cam = camera_pose((s.t_n, s.t_e, s.t_d), s.t_roll, s.t_pitch, s.t_yaw, tilt)
        if obstacles:
            clear = min(clear, obstacles.clearance((s.t_n, s.t_e, s.t_d)))
        while actions and locked and t >= LOCK_AT + actions[0][0]:
            act(actions.pop(0)[1], t)

        if t >= due["telemetry"]:           # 25 Hz over Bluetooth
            due["telemetry"] += 0.04
            agl = above() + rng.gauss(0, 0.03)
            reach = 5.0 if size.key == "S" else 10.0        # RNGFND1_MAX
            to_core.append((t + rng.uniform(0.02, 0.05), "vehicle", (
                t + clock_error, (s.n, s.e, s.d), (s.vn, s.ve, s.vd), s.roll, s.pitch, s.yaw, agl if 0 <= agl < reach else math.nan)))
        if t >= due["imu"]:
            due["imu"] += 0.02
            to_core.append((t + 0.005, "camera", (t, cam.elevation + imu_bias[0] + rng.gauss(0, 0.002), cam.roll + imu_bias[1] + rng.gauss(0, 0.002))))
        reports = []
        if ring and t >= due["ring"]:
            due["ring"] += Ring.PERIOD
            reports.append((0, dc.FRAME_BODY, t, ring.scan(s, obstacles, people)))
        if scanner and (turn := scanner.step(t, dt, s, obstacles, people)):
            reports.append((3, dc.FRAME_BODY, *turn))
        if depth and t >= due["depth"]:
            due["depth"] += Depth.PERIOD
            reports.append((1, dc.FRAME_CAMERA, t, depth.scan(cam, obstacles, people)))
        for source, kind, stamp, rows in reports:
            to_core.append((t + sensor_latency + noise.uniform(0, 0.03), "obstacles", (source, kind, stamp + noise.normal(0, 0.005), np.ascontiguousarray(rows))))
        hidden = {0} if any(a <= t < b for a, b in sc.hidden) else set()
        if t >= due["frame"]:
            due["frame"] += 1 / fps
            frames.append((t + latency + abs(rng.gauss(0, 0.01)), t + rng.gauss(0, 0.002), detector.detect(people, hidden, cam, 1 / fps, obstacles if obstacles else None)))
        for _ in range(len(to_core)):
            arrival, kind, args = to_core.popleft()
            if arrival > t:
                to_core.append((arrival, kind, args))
            elif kind == "vehicle":
                core.set_vehicle(*args)
            elif kind == "camera":
                core.set_camera(*args)
            else:
                core.obstacles(*args)
        while frames and frames[0][0] <= t:
            _, stamp, found = frames.popleft()
            dets = [dc.detection(*f[1:6], f[6], truncated=f[7]) for f in found]
            who = [f[0] for f in found]
            if not locked:
                if stamp >= LOCK_AT and 0 in who and core.lock(stamp, dets, who.index(0)) >= 0:
                    locked = True
                    core.set_shot(t, shot)
            else:
                k = core.frame(stamp, dets)
                associated = who[k] if k >= 0 else associated

        if t >= due["control"]:
            due["control"] += CONTROL_DT
            c = core.step(t)
            commands.append((t + 0.03, c.cam_elevation, (c.vel.x, c.vel.y, c.vel.z), c.yaw_rate) if c.valid else (t + 0.03, c.cam_elevation, (0, 0, 0), 0))
            q, est = people[0], core.subject()
            dist, height = math.hypot(s.t_n - q.n, s.t_e - q.e), -s.t_d - q.up
            if locked and ref["dist"] is None:
                ref = dict(dist=dist, height=height, t=t)
            run = min(t - ref["t"], shot.duration) if shot.duration > 0 else 0.0
            want_d = shot.distance if math.isfinite(shot.distance) else (ref["dist"] or dist) + shot.distance_rate * run
            want_h = shot.height if math.isfinite(shot.height) else (ref["height"] or height) + shot.height_rate * run
            box = true_box(q, cam)
            roll = cam.roll
            if box:     # framing error in the levelled image
                x, y = box.centre
                x, y = x * math.cos(roll) - y * math.sin(roll) - shot.frame_x, x * math.sin(roll) + y * math.cos(roll) - shot.frame_y
            else:
                x, y = 9.0, 9.0
            v = q.velocity
            visible = 0 not in hidden and (not obstacles or sum(in_sight(q, cam, obstacles)) >= 6)
            mission = core.mission()
            row = dict(
                t=t, status=est.status, dist=dist, height=height, want_dist=want_d, want_height=want_h, x=x, y=y,
                inside=box is not None and box.inside(lens), visible=visible, true_n=q.n, true_e=q.e, veh_n=s.t_n, veh_e=s.t_e,
                est_n=est.pos.x - s.n + s.t_n, est_e=est.pos.y - s.e + s.t_e, est_sigma=est.pos_sigma, acc=math.hypot(c.vel.x - last_cmd[0], c.vel.y - last_cmd[1]) / CONTROL_DT, agl=above(),
                roll=roll, tilt=tilt, yaw_rate=c.yaw_rate, speed=math.hypot(s.t_vn, s.t_ve), flags=c.limit_flags, wrong=associated > 0,
                range_err=math.hypot(est.pos.x - s.n, est.pos.y - s.e) - dist if locked else 0.0, vel_err=math.hypot(est.vel.x - v[0], est.vel.y - v[1]) if locked else 0.0,
                valid=c.valid, cmd_n=c.vel.x, cmd_e=c.vel.y, cmd_up=-c.vel.z, image_h=box.y1 - box.y0 if box else 0.0, est_vn=est.vel.x, est_ve=est.vel.y, est_h=est.pos.z - s.d,
                clear=clear, mode=c.mode, item=mission.item, phase=mission.return_phase, events=c.events, eta=mission.return_eta, stored=mission.obstacle_count)
            clear = math.inf
            last_cmd = (c.vel.x, c.vel.y, c.vel.z)
            for key, value in row.items():
                log[key].append(value)
    return log
