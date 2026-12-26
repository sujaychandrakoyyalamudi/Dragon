"""What the phone sees: people with moving limbs on terrain, the tilt cradle, the camera and a person detector.

The body model is deliberately richer than the one inside the core (a vertical segment), so the
tests also cover the core's modelling error.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable

LENSES = {"1x": (math.tan(math.radians(36)), math.tan(math.radians(22))),       # half width, half height, tangent
          "0.5x": (math.tan(math.radians(53)), math.tan(math.radians(37)))}


def smooth(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def timeline(points, t):
    """Value of the last (time, value) entry that has started."""
    value = points[0][1]
    for start, v in points:
        if t < start:
            break
        value = v
    return value


class Person:
    """Walks along a heading/speed timeline.

    path      [(t, (speed m/s, heading deg)), ...]
    posture   [(t, "stand" | "sit" | "crouch" | "arms"), ...]
    height    real body height, which differs from what the core is told
    """
    POSTURE = {"stand": (1.0, 0.0), "sit": (0.72, 0.0), "crouch": (0.58, 0.0), "arms": (1.0, 1.0)}

    def __init__(self, position, path, terrain: Callable[[float, float], float], *, height=1.78, posture=((0, "stand"),), posture_time=1.0, weave=0.0):
        self.n, self.e = position
        self.path, self.terrain, self.height, self.weave = path, terrain, height, weave
        self.postures, self.posture_time = posture, posture_time
        self.vn = self.ve = self.speed = 0.0
        self.heading = math.radians(path[0][1][1])
        self.phase, self.scale, self.arms = 0.0, 1.0, 0.0
        self.up = terrain(self.n, self.e)

    def step(self, t: float, dt: float) -> None:
        speed, heading = timeline(self.path, t)
        aim = math.radians(heading) + self.weave * math.sin(0.35 * t)
        dn, de = speed * math.cos(aim) - self.vn, speed * math.sin(aim) - self.ve
        change = math.hypot(dn, de)
        if change > 1e-9:       # walkers change speed with up to 2.7 m/s2, runners with up to 4
            step = min(change * dt / 0.15, (2.0 + 0.5 * max(self.speed, speed)) * dt) / change
            self.vn, self.ve = self.vn + step * dn, self.ve + step * de
        self.speed = math.hypot(self.vn, self.ve)
        if self.speed > 0.15:
            turn = math.remainder(math.atan2(self.ve, self.vn) - self.heading, 2 * math.pi)
            self.heading += max(-6 * dt, min(6 * dt, turn * dt / 0.1))
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.up = self.terrain(self.n, self.e)
        self.phase += 2 * math.pi * (0.55 + 0.27 * self.speed) * dt if self.speed > 0.1 else 0.0
        scale, arms = self.POSTURE[timeline(self.postures, t)]
        change = dt / self.posture_time     # a posture change takes this long from start to end
        self.scale += max(-0.45 * change, min(0.45 * change, scale - self.scale))
        self.arms += max(-change, min(change, arms - self.arms))

    @property
    def velocity(self):
        return self.vn, self.ve

    def body(self):
        """[(forward, right, up, radius), ...] in metres relative to the feet."""
        h, s = self.height, self.scale
        swing = min(0.5, 0.25 * self.speed) * math.sin(self.phase)
        bob = min(0.05, 0.02 * self.speed) * abs(math.cos(self.phase))
        lift = 0.12 * min(1.0, self.speed / 1.5)
        a = self.arms
        hand = 0.48 * h * s * (1 - a) + 1.20 * h * a
        bend = (1 - s) * 0.9                    # knees and hips go forward and back when sitting
        return [(0.02, 0, 0.935 * h * s + bob, 0.11),
                (0, 0.19, 0.81 * h * s + bob, 0.06), (0, -0.19, 0.81 * h * s + bob, 0.06),
                (0.9 * swing * (1 - a), 0.27, hand + bob, 0.05), (-0.9 * swing * (1 - a), -0.27, hand + bob, 0.05),
                (-0.5 * bend, 0.12, 0.52 * h * s, 0.10), (-0.5 * bend, -0.12, 0.52 * h * s, 0.10),
                (bend, 0.10, 0.28 * h, 0.06), (bend, -0.10, 0.28 * h, 0.06),
                (swing + 0.18, 0.10, 0.04 + lift * max(0, math.cos(self.phase)), 0.04), (swing - 0.08, 0.10, 0.04, 0.04),
                (-swing + 0.18, -0.10, 0.04 + lift * max(0, -math.cos(self.phase)), 0.04), (-swing - 0.08, -0.10, 0.04, 0.04)]


@dataclass
class Pose:
    """Camera position (NED) and axes: optical axis f, image right r, image down d."""
    pos: tuple
    f: tuple
    r: tuple
    d: tuple

    @property
    def elevation(self) -> float:
        return math.asin(max(-1.0, min(1.0, -self.f[2])))

    @property
    def roll(self) -> float:
        az = math.atan2(self.f[1], self.f[0])
        r0 = (-math.sin(az), math.cos(az), 0.0)
        d0 = (-self.f[2] * math.cos(az), -self.f[2] * math.sin(az), math.hypot(self.f[0], self.f[1]))
        return math.atan2(sum(a * b for a, b in zip(self.r, d0)), sum(a * b for a, b in zip(self.r, r0)))

    def project(self, n: float, e: float, d: float):
        """(x, y, depth) of a world point in tangent coordinates; None behind the camera."""
        a, b, c = n - self.pos[0], e - self.pos[1], d - self.pos[2]
        z = self.f[0] * a + self.f[1] * b + self.f[2] * c
        if z < 0.2:
            return None
        return ((self.r[0] * a + self.r[1] * b + self.r[2] * c) / z, (self.d[0] * a + self.d[1] * b + self.d[2] * c) / z, z)


def camera_pose(pos, roll: float, pitch: float, yaw: float, tilt: float, lever: float = 0.1) -> Pose:
    """Camera on a tilt-only cradle `lever` metres ahead of the vehicle's position."""
    cr, sr, cp, sp, cy, sy = (g(x) for x in (roll, pitch, yaw) for g in (math.cos, math.sin))
    ax = (cp * cy, cp * sy, -sp)
    ay = (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp)
    az = (cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp)
    c, s = math.cos(tilt), math.sin(tilt)
    return Pose(tuple(p + lever * a for p, a in zip(pos, ax)), tuple(c * a - s * b for a, b in zip(ax, az)), ay,
                tuple(s * a + c * b for a, b in zip(ax, az)))


class Cradle:
    """Tilt servo driven by ArduPilot's servo mount: tilt = commanded elevation - vehicle pitch (bank is ignored there)."""

    def __init__(self, rng: random.Random, limits=(-math.radians(90), math.radians(45))):
        self.tilt, self.target, self.limits = 0.0, 0.0, limits
        self.offset = rng.gauss(0, math.radians(1.5))   # servo zero error
        self._command = 0.0
        self._next = 0.0

    def step(self, t: float, dt: float, elevation: float, pitch: float) -> float:
        if t >= self._next:         # 50 Hz servo frame, 0.2 deg deadband
            self._next = t + 0.02
            wanted = max(self.limits[0], min(self.limits[1], elevation - pitch))
            if abs(wanted - self._command) > math.radians(0.2):
                self._command = wanted
        rate = (self._command + self.offset - self.tilt) / 0.05
        self.tilt += max(-7.0, min(7.0, rate)) * dt     # 60 deg in 0.15 s under load
        return self.tilt


@dataclass
class Box:
    """Exact box of one person in one frame and how much of it the frame shows."""
    x0: float
    y0: float
    x1: float
    y1: float
    depth: float
    centre: tuple           # projection of the middle between feet and top of the head

    def inside(self, lens) -> bool:
        return self.x0 >= -lens[0] and self.x1 <= lens[0] and self.y0 >= -lens[1] and self.y1 <= lens[1]


def true_box(p: Person, cam: Pose) -> Box | None:
    c, s = math.cos(p.heading), math.sin(p.heading)
    x0 = y0 = 1e9
    x1 = y1 = -1e9
    for forward, right, up, radius in p.body():
        q = cam.project(p.n + forward * c - right * s, p.e + forward * s + right * c, -(p.up + up))
        if q is None:
            return None
        r = radius / q[2]
        x0, x1, y0, y1 = min(x0, q[0] - r), max(x1, q[0] + r), min(y0, q[1] - r), max(y1, q[1] + r)
    m = cam.project(p.n, p.e, -(p.up + 0.5 * p.height * p.scale))
    return Box(x0, y0, x1, y1, m[2], m[:2])


@dataclass
class Detector:
    """Person detector: jitter, slow box breathing, a constant bias, missed frames, truncation, mutual occlusion."""
    rng: random.Random
    lens: tuple
    miss: float = 0.05
    appearance: bool = False                # whether the app supplies a similarity to the subject
    _drift: dict = field(default_factory=dict)
    _bias: tuple = ()

    def detect(self, people: list[Person], hidden: set, cam: Pose, dt: float):
        """[(person index, x0, y0, x1, y1, confidence, appearance, truncated), ...]"""
        rng, (w, h) = self.rng, self.lens
        if not self._bias:
            self._bias = tuple(rng.gauss(0, 0.015) for _ in range(4))
        boxes = {i: b for i, p in enumerate(people) if i not in hidden and (b := true_box(p, cam)) is not None}
        out = []
        for i, b in boxes.items():
            if rng.random() < self.miss:
                continue
            size, a = b.y1 - b.y0, math.exp(-dt / 0.4)
            cover = 0.0
            for j, o in boxes.items():      # somebody nearer to the camera in front of this person
                if j != i and o.depth < b.depth:
                    ow, oh = min(b.x1, o.x1) - max(b.x0, o.x0), min(b.y1, o.y1) - max(b.y0, o.y0)
                    if ow > 0 and oh > 0:
                        cover = max(cover, ow * oh / ((b.x1 - b.x0) * size))
            if cover > 0.5:
                continue
            drift = self._drift.setdefault(i, [0.0] * 4)
            edges = []
            for k, edge in enumerate((b.x0, b.y0, b.x1, b.y1)):
                drift[k] = a * drift[k] + math.sqrt(1 - a * a) * rng.gauss(0, 0.02)
                jitter = rng.gauss(0, 0.015) + (rng.gauss(0, 0.15) if rng.random() < 0.005 else 0.0)
                edges.append(edge + size * (drift[k] + jitter + self._bias[k]) + rng.gauss(0, 2 * w / 640))
            x0, y0, x1, y1 = max(edges[0], -w), max(edges[1], -h), min(edges[2], w), min(edges[3], h)
            if x1 - x0 < 0.3 * (edges[2] - edges[0]) or y1 - y0 < 0.3 * (edges[3] - edges[1]):
                continue                    # mostly outside the frame
            if size * 360 / (2 * h) < rng.uniform(8, 16):
                continue                    # too small for the detector, in lines of a 360 line image
            cut = (1 if x0 <= -w else 0) | (2 if y0 <= -h else 0) | (4 if x1 >= w else 0) | (8 if y1 >= h else 0)
            like = max(0.0, min(1.0, rng.gauss(0.78, 0.1) if i == 0 else rng.gauss(0.32, 0.12))) if self.appearance else math.nan
            out.append((i, x0, y0, x1, y1, max(0.3, min(0.98, rng.gauss(0.88, 0.05))), like, cut))
        rng.shuffle(out)
        return out
