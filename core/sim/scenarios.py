"""Scenarios and the closed loop: vehicle + cradle + camera + detector + links + autonomy core.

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

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))
import dragon_core as dc  # noqa: E402
from vehicle import DRAGON_L, DRAGON_S  # noqa: E402
from world import LENSES, Cradle, Detector, Person, camera_pose, true_box  # noqa: E402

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
    gale: tuple             # mean wind, turbulence, gust peak in the wind scenario (design limits of the vehicle)


S = Size("S", dc.VEHICLE_S, DRAGON_S, "0.5x", 5.0, 2.5, (3, 0.2), 2.8, (8, 0.18, 4))
L = Size("L", dc.VEHICLE_L, DRAGON_L, "1x", 14.0, 5.0, (6, 0.2), 3.8, (15, 0.18, 5))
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
    """Run a scenario.  Returns columns sampled at 20 Hz; everything about people is truth."""
    rng = random.Random(seed * 7919 + 17)
    cfg = config or dc.vehicle_config(size.config)
    cfg.limits.max_radius_from_home = 150      # open country: the app moves the flight controller's fence along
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
    due = dict(frame=0.0, telemetry=0.0, imu=0.0, control=0.0)
    locked = False
    associated = -1
    log: dict[str, list] = {k: [] for k in (
        "t status dist height want_dist want_height x y inside visible true_n true_e veh_n veh_e est_n est_e est_sigma acc agl roll tilt "
        "yaw_rate speed flags wrong range_err vel_err valid cmd_n cmd_e cmd_up image_h est_vn est_ve est_h").split()}
    ref = dict(dist=None, height=None, t=0.0)
    last_cmd = (0.0, 0.0, 0.0)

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

        if t >= due["telemetry"]:           # 25 Hz over Bluetooth
            due["telemetry"] += 0.04
            ground = terrain(s.t_n, s.t_e)
            agl = -s.t_d - ground + rng.gauss(0, 0.03)
            reach = 5.0 if size.key == "S" else 10.0        # RNGFND1_MAX
            to_core.append((t + rng.uniform(0.02, 0.05), "vehicle", (
                t + clock_error, (s.n, s.e, s.d), (s.vn, s.ve, s.vd), s.roll, s.pitch, s.yaw, agl if 0 <= agl < reach else math.nan)))
        if t >= due["imu"]:
            due["imu"] += 0.02
            to_core.append((t + 0.005, "camera", (t, cam.elevation + imu_bias[0] + rng.gauss(0, 0.002), cam.roll + imu_bias[1] + rng.gauss(0, 0.002))))
        hidden = {0} if any(a <= t < b for a, b in sc.hidden) else set()
        if t >= due["frame"]:
            due["frame"] += 1 / fps
            frames.append((t + latency + abs(rng.gauss(0, 0.01)), t + rng.gauss(0, 0.002), detector.detect(people, hidden, cam, 1 / fps)))
        for _ in range(len(to_core)):
            arrival, kind, args = to_core.popleft()
            if arrival > t:
                to_core.append((arrival, kind, args))
            elif kind == "vehicle":
                core.set_vehicle(*args)
            else:
                core.set_camera(*args)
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
            row = dict(
                t=t, status=est.status, dist=dist, height=height, want_dist=want_d, want_height=want_h, x=x, y=y,
                inside=box is not None and box.inside(lens), visible=0 not in hidden, true_n=q.n, true_e=q.e, veh_n=s.t_n, veh_e=s.t_e,
                est_n=est.pos.x - s.n + s.t_n, est_e=est.pos.y - s.e + s.t_e, est_sigma=est.pos_sigma, acc=math.hypot(c.vel.x - last_cmd[0], c.vel.y - last_cmd[1]) / CONTROL_DT, agl=-s.t_d - terrain(s.t_n, s.t_e),
                roll=roll, tilt=tilt, yaw_rate=c.yaw_rate, speed=math.hypot(s.t_vn, s.t_ve), flags=c.limit_flags, wrong=associated > 0,
                range_err=math.hypot(est.pos.x - s.n, est.pos.y - s.e) - dist if locked else 0.0, vel_err=math.hypot(est.vel.x - v[0], est.vel.y - v[1]) if locked else 0.0,
                valid=c.valid, cmd_n=c.vel.x, cmd_e=c.vel.y, cmd_up=-c.vel.z, image_h=box.y1 - box.y0 if box else 0.0, est_vn=est.vel.x, est_ve=est.vel.y, est_h=est.pos.z - s.d)
            last_cmd = (c.vel.x, c.vel.y, c.vel.z)
            for key, value in row.items():
                log[key].append(value)
    return log
