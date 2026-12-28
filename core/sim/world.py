"""What the sensors see: people with moving limbs on terrain, obstacles, the tilt cradle, the camera with a person
detector, and the distance sensors.

The body model is deliberately richer than the one inside the core (a vertical segment), so the
tests also cover the core's modelling error.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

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


def camera_pose(pos, roll: float, pitch: float, yaw: float, tilt: float, lens=(0.0, 0.0, 0.0)) -> Pose:
    """Camera on a tilt-only cradle, `lens` metres ahead, to the right and below the vehicle's position."""
    cr, sr, cp, sp, cy, sy = (g(x) for x in (roll, pitch, yaw) for g in (math.cos, math.sin))
    ax = (cp * cy, cp * sy, -sp)
    ay = (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp)
    az = (cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp)
    c, s = math.cos(tilt), math.sin(tilt)
    return Pose(tuple(p + lens[0] * x + lens[1] * y + lens[2] * z for p, x, y, z in zip(pos, ax, ay, az)), tuple(c * a - s * b for a, b in zip(ax, az)), ay,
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


def body_points(p: Person):
    c, s = math.cos(p.heading), math.sin(p.heading)
    return [(p.n + forward * c - right * s, p.e + forward * s + right * c, -(p.up + up), radius) for forward, right, up, radius in p.body()]


def in_sight(p: Person, cam: Pose, obstacles: Obstacles) -> list[bool]:
    """For each part of the body: can the camera see its middle, left or right side?"""
    parts = np.array(body_points(p))
    q = parts[:, :3] - cam.pos
    aside = np.column_stack([-q[:, 1], q[:, 0], np.zeros(len(q))]) / np.maximum(np.hypot(q[:, 0], q[:, 1]), 0.1)[:, None] * 0.8 * parts[:, 3:]
    q = np.concatenate([q, q + aside, q - aside])
    far = np.linalg.norm(q, axis=1)
    return list((obstacles.cast(cam.pos, q / far[:, None], far.max()) > far - 0.05).reshape(3, -1).any(0))


def true_box(p: Person, cam: Pose, seen: list[bool] | None = None) -> Box | None:
    """Box around the whole body, or around the points of it that are in sight."""
    x0 = y0 = 1e9
    x1 = y1 = -1e9
    for i, (n, e, d, radius) in enumerate(body_points(p)):
        q = cam.project(n, e, d)
        if q is None:
            return None
        if seen and not seen[i]:
            continue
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
    _drift: dict = field(default_factory=dict)
    _bias: tuple = ()

    def detect(self, people: list[Person], hidden: set, cam: Pose, dt: float, obstacles: Obstacles | None = None):
        """[(person index, x0, y0, x1, y1, confidence, truncated), ...]"""
        rng, (w, h) = self.rng, self.lens
        if not self._bias:
            self._bias = tuple(rng.gauss(0, 0.015) for _ in range(4))
        boxes = {}
        for i, p in enumerate(people):
            seen = in_sight(p, cam, obstacles) if obstacles else None
            if i in hidden or (seen and sum(seen) < 0.4 * len(seen)):
                continue
            if (b := true_box(p, cam, seen)) is not None:
                boxes[i] = b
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
            out.append((i, x0, y0, x1, y1, max(0.3, min(0.98, rng.gauss(0.88, 0.05))), cut))
        rng.shuffle(out)
        return out


class Looks:
    """What the app says about the looks of everybody in a picture (Looks in Appearance.swift), as numbers from 0 to 1: who comes into the picture is
    compared at once, everybody every 0.15 s, or once a second while there is only the person and no doubt about them.  In that case the number is at
    least 0.5.  After a gap, or once somebody covers a part of them, there is a doubt until a comparison gives 0.6 or the core has followed them for 3 s.
    How well a comparison tells people apart is assumed: nothing has been measured on a phone yet.  One in ten comes to nothing."""

    KINDS = {"app": "as it works in good light: 0.78 +- 0.1 for the person, 0.32 +- 0.12 for others",
             "dim": "the same in poor light: only 0.45 to 0.55 for the person",
             "late": "the person looks different after a gap: 0.3 to 0.4 for a second, then rising to 0.7 in another",
             "blank": "it cannot tell: 0.5 for everybody", "none": "nothing at all: NaN"}

    def __init__(self, kind: str, learned: float, rng: random.Random):
        self.kind, self.learned, self.rng = kind, learned, rng      # learned: s, when it has learned what the person looks like
        self.pictures: list = []            # the last three: (t, boxes, scores, which of them were compared)
        self.compared = self.company = self.owner_seen = self.back = -math.inf
        self.followed: tuple | None = (0.0, 0.0, True)      # since when, until when, no doubt that it is the person

    def comparison(self, i: int, t: float) -> float:
        rng = self.rng
        if rng.random() < 0.1:
            return math.nan
        if i:
            return max(0.0, min(1.0, rng.gauss(random.Random(i).gauss(0.32, 0.08), 0.09)))
        if self.kind == "dim":
            return rng.uniform(0.45, 0.55)
        if self.kind == "late" and t - self.back < 1:
            return rng.uniform(0.3, 0.4)
        return max(0.0, min(1.0, rng.gauss(0.78, 0.1) if self.kind == "app" else 0.35 + 0.35 * min(t - self.back - 1, 1.0) + rng.gauss(0, 0.03)))

    @staticmethod
    def overlap(a, b) -> float:
        w, h = min(a[3], b[3]) - max(a[1], b[1]), min(a[4], b[4]) - max(a[2], b[2])
        area = lambda d: (d[3] - d[1]) * (d[4] - d[2])  # noqa: E731
        return w * h / (area(a) + area(b) - w * h) if w > 0 and h > 0 else 0.0

    def unbroken(self, t: float) -> bool:
        return self.followed is not None and self.followed[1] >= max((p[0] for p in self.pictures if p[0] < t), default=math.inf)

    def same(self, t: float) -> bool:
        return self.unbroken(t) or (self.followed is not None and t - self.followed[1] <= 0.25 and t - self.company > 1.0)

    def scores(self, t: float, found: list, place: tuple[float, float]) -> list[float]:
        """For the boxes of Detector.detect(); place: where the core expects the person in the picture."""
        if self.kind == "none" or t < self.learned:
            return [math.nan] * len(found)
        if self.kind == "blank":
            return [0.5] * len(found)
        old = self.pictures[-1] if self.pictures else (0, [], [], [])
        scores = [math.nan] * len(found)
        for i, d in enumerate(found):
            before = [j for j, q in enumerate(old[1]) if self.overlap(q, d) > 0.3]
            if len(before) == 1 and sum(self.overlap(q, old[1][before[0]]) > 0.3 for q in found) == 1:
                scores[i] = old[2][before[0]]
        if len(found) > 1:
            self.company = t
        expected = math.isfinite(place[0])
        away = [math.hypot((d[1] + d[3]) / 2 - (place[0] if expected else 0), (d[2] + d[4]) / 2 - (place[1] if expected else 0)) for d in found]
        certain = self.followed is not None and self.followed[2] and self.same(t)
        if any(d[0] == 0 for d in found):
            if 0.3 < t - self.owner_seen < math.inf:
                self.back = t
            self.owner_seen = t
        calm = certain and t - self.followed[0] >= 2.5 and len(found) == 1 and scores[0] > 0.6
        due = t - self.compared >= (1.0 if calm else 0.15) - 1e-6
        if due and found:
            self.compared = t
        fresh = [False] * len(found)
        for i in sorted(range(len(found)), key=away.__getitem__)[:4]:
            if (due or math.isnan(scores[i])) and not math.isnan(like := self.comparison(found[i][0], t)):
                scores[i], fresh[i] = like, True
        self.pictures = [*self.pictures[-2:], (t, found, scores, fresh)]
        out = []
        for i, d in enumerate(found):
            alone = away[i] < d[4] - d[2] and all(j == i or (away[j] > 2 * away[i] and self.overlap(d, q) == 0) for j, q in enumerate(found))
            like = 0.5 if math.isnan(scores[i]) else scores[i]
            out.append(max(like, 0.5) if certain and expected and alone else like)
        return out

    def learn(self, t: float, k: int, tracking: bool):
        """The core has followed the box k of that picture, or nobody (-1)."""
        if not tracking or k < 0 or not self.pictures or self.pictures[-1][0] != t:
            return
        _, found, scores, fresh = self.pictures[-1]
        if any(j != k and self.overlap(q, found[k]) > 0 for j, q in enumerate(found)):
            self.followed = None
            return
        since = self.followed[0] if self.unbroken(t) else t
        self.followed = since, t, (self.same(t) and self.followed[2]) or t - since > 3.0 or (fresh[k] and scores[k] >= 0.6)


# ------------------------------------------------------------------------------------------------- obstacles

class Obstacles:
    """Vertical cylinders (n, e, radius, bottom, top) and boxes (n, e, length, width, heading of the length in deg, bottom, top) on the
    plane up = ground[0] + ground[1] n + ground[2] e.  Heights are metres up in the world frame."""

    def __init__(self, cylinders=(), boxes=(), ground=(0.0, 0.0, 0.0)):
        self.cylinders = np.array(cylinders, float).reshape(-1, 5)
        self.boxes = np.array(boxes, float).reshape(-1, 7)
        self.ground = ground

    def __bool__(self):
        return len(self.cylinders) + len(self.boxes) > 0

    def _local(self, p):
        """Coordinates of world points (m, 3: n, e, up) along the length, the width and up from the middle of each box."""
        a = np.radians(self.boxes[:, 4])
        q = p[:, None, :2] - self.boxes[None, :, :2]
        return np.stack([q[..., 0] * np.cos(a) + q[..., 1] * np.sin(a), -q[..., 0] * np.sin(a) + q[..., 1] * np.cos(a)], -1)

    def cast(self, origin, rays, reach: float, people=(), ground=False):
        """Distance to the first surface along each ray (NED unit vectors, m x 3); inf beyond reach."""
        o, d = np.array([origin[0], origin[1], -origin[2]]), rays * (1, 1, -1)
        best = np.full(len(d), np.inf)
        c = self.cylinders
        if people:
            c = np.vstack([c, [(p.n, p.e, 0.24, p.up, p.up + p.height * p.scale) for p in people]])
        c = c[np.hypot(c[:, 0] - o[0], c[:, 1] - o[1]) - c[:, 2] < reach]
        with np.errstate(divide="ignore", invalid="ignore"):
            if len(c):
                q = o[:2] - c[:, :2]
                a, b, c0 = (d[:, :2] ** 2).sum(1)[:, None], d[:, :2] @ q.T, (q ** 2).sum(1) - c[:, 2] ** 2
                root = b * b - a * c0
                t = np.where(root > 0, (-b - np.sqrt(np.maximum(root, 0))) / a, np.inf)
                up = o[2] + t * d[:, 2:]
                best = np.minimum(best, np.where((t > 0) & (up >= c[:, 3]) & (up <= c[:, 4]), t, np.inf).min(1))
                for k in (3, 4):        # bottom and top
                    t = (c[:, k] - o[2]) / d[:, 2:]
                    at = q[None] + t[..., None] * d[:, None, :2]
                    best = np.minimum(best, np.where((t > 0) & ((at ** 2).sum(-1) < c[:, 2] ** 2), t, np.inf).min(1))
            if len(self.boxes):
                b = self.boxes
                start = self._local(o[None])[0]
                a = np.radians(b[:, 4])
                way = np.stack([d[:, :1] * np.cos(a) + d[:, 1:2] * np.sin(a), -d[:, :1] * np.sin(a) + d[:, 1:2] * np.cos(a), np.repeat(d[:, 2:], len(b), 1)], -1)
                lo = np.stack([-b[:, 2] / 2 - start[:, 0], -b[:, 3] / 2 - start[:, 1], b[:, 5] - o[2]], -1) / way
                hi = np.stack([b[:, 2] / 2 - start[:, 0], b[:, 3] / 2 - start[:, 1], b[:, 6] - o[2]], -1) / way
                near, far = np.minimum(lo, hi).max(-1), np.maximum(lo, hi).min(-1)
                best = np.minimum(best, np.where((near > 0) & (near <= far), near, np.inf).min(1))
            if ground:
                g = self.ground
                t = (g[0] + g[1] * o[0] + g[2] * o[1] - o[2]) / (d[:, 2] - g[1] * d[:, 0] - g[2] * d[:, 1])
                best = np.minimum(best, np.where(t > 0, t, np.inf))
        return np.where(best < reach, best, np.inf)

    def clearance(self, pos, radius: float, low: float, high: float) -> float:
        """Distance to the nearest surface from an upright cylinder around a point, from `low` m below it to `high` m above; 0 = contact."""
        best = math.inf
        up = -pos[2]
        gap = lambda flat, bottom, top: np.hypot(np.maximum(flat - radius, 0), np.maximum(np.maximum(bottom - up - high, up - low - top), 0)).min()  # noqa: E731
        if len(c := self.cylinders):
            best = gap(np.maximum(np.hypot(c[:, 0] - pos[0], c[:, 1] - pos[1]) - c[:, 2], 0), c[:, 3], c[:, 4])
        if len(b := self.boxes):
            side = np.maximum(np.abs(self._local(np.array([[pos[0], pos[1], up]]))[0]) - b[:, 2:4] / 2, 0)
            best = min(best, gap(np.hypot(side[:, 0], side[:, 1]), b[:, 5], b[:, 6]))
        return float(best)


def attitude(roll: float, pitch: float, yaw: float):
    """Matrix whose columns are the vehicle's forward, right and down axes."""
    cr, sr, cp, sp, cy, sy = (g(x) for x in (roll, pitch, yaw) for g in (math.cos, math.sin))
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy], [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy], [-sp, sr * cp, cr * cp]])


class Ring:
    """Six 8 x 8 zone distance sensors of 60 x 60 deg around the vehicle, `out` m from its centre, and one that looks up (VL53L7CX),
    10 Hz.  Reach by the data sheet (DS13865, page 22, 90 % detection): 0.35 to 0.5 m at 5 klx, a dull day, and 0.8 to 2 m in the dark."""
    PERIOD = 0.1

    def __init__(self, rng: np.random.Generator, reach: float, out: float):
        self.rng, self.reach, self.out = rng, reach, out
        tan = lambda i: np.tan(np.radians((i - 3.5) * 7.5))  # noqa: E731
        row, col = (x.ravel() for x in np.mgrid[0:8, 0:8])
        sub = [(-0.25, -0.25), (-0.25, 0.25), (0.25, -0.25), (0.25, 0.25)]
        centre = np.stack([np.ones(64), tan(col), tan(row)], -1)                                    # sensor frame: ahead, right, down
        rays = np.stack([np.stack([np.ones(64), tan(col + b), tan(row + a)], -1) for a, b in sub], 1)
        turns = [attitude(0, 0, math.radians(60 * k)) for k in range(6)] + [attitude(0, math.pi / 2, 0)]
        self.at = np.vstack([np.tile(m @ (out, 0, 0), (64, 1)) for m in turns])
        self.centre = np.vstack([centre @ m.T for m in turns])
        length = np.linalg.norm(rays, axis=-1)
        self.slant = np.tile(1 / length, (7, 1))
        self.rays = np.vstack([(rays / length[..., None]) @ m.T for m in turns])

    def scan(self, s, world: Obstacles, people):
        """(points in the body frame, radii) as rows x, y, z, r."""
        m = attitude(s.t_roll, s.t_pitch, s.t_yaw)
        t = world.cast((s.t_n, s.t_e, s.t_d), self.rays.reshape(-1, 3) @ m.T, self.reach + self.out, people, ground=True).reshape(-1, 4)
        hits = np.isfinite(t).sum(1)
        ok = self.rng.random(len(t)) > 0.5 ** hits              # part of a zone gives a weak signal
        d = np.where(np.isfinite(t), t * self.slant, np.inf)[ok].min(1)
        d = d * self.rng.normal(1, 0.02, len(d)) + self.rng.normal(0, 0.02, len(d))
        return np.column_stack([self.at[ok] + d[:, None] * self.centre[ok], np.maximum(d * math.tan(math.radians(3.75)), 0.03)])


class Scanner:
    """Rotating LiDAR above the vehicle's centre (LDROBOT STL-27L): 10 turns a second in the vehicle's own plane, 2 deg bins.
    The app hands each quarter of a turn to the core with its own time."""

    def __init__(self, rng: np.random.Generator, reach: float, above: float):
        """Sees reliably up to `reach` and less and less up to 4 m more; `above`: m from the vehicle's centre up to the beam."""
        self.rng, self.reach, self.above, self.bin, self.rows, self.began = rng, reach, above, 0, [], 0.0
        self.rise = math.tan(math.radians(rng.uniform(0.5, 2)))     # the beam's own error by the data sheet; nobody has measured it

    def step(self, t: float, dt: float, s, world: Obstacles, people):
        """Call every physics step.  Returns (time, rows) when a quarter is complete."""
        n = round(dt / 0.1 * 180)
        if not self.rows:
            self.began = t
        a = np.radians(2 * (self.bin + np.arange(n)))
        sub = np.radians((-0.67, 0.0, 0.67))
        at = np.array((0.0, 0.0, -self.above))
        angle = (a[:, None] + sub).ravel()
        m = attitude(s.t_roll, s.t_pitch, s.t_yaw)
        rays = np.stack([np.cos(angle), np.sin(angle), np.full(len(angle), -self.rise)], -1) @ m.T
        d = world.cast(np.array((s.t_n, s.t_e, s.t_d)) + m @ at, rays, self.reach + 4, people, ground=True).reshape(-1, 3).min(1)
        # Dark surfaces are lost first when it gets far.
        ok = np.isfinite(d) & (d > 0.2) & (self.rng.random(n) < 0.95 * np.clip((self.reach + 4 - np.where(np.isfinite(d), d, 99)) / 4, 0, 1))
        d = d[ok] + self.rng.normal(0, 0.02, ok.sum())
        self.rows.append(np.column_stack([d * np.cos(a[ok]), d * np.sin(a[ok]), np.full(len(d), -self.above), np.maximum(d * math.tan(math.radians(1)), 0.05)]))
        self.bin += n
        if self.bin % 45 >= n and self.bin < 180:
            return None
        self.bin %= 180
        rows, self.rows = np.vstack(self.rows), []
        return 0.5 * (self.began + t), rows


class Depth:
    """The phone's depth picture along the camera axis (72 x 54 deg, 4 m outdoors) as the nearest reading of each of 16 x 12 tiles, 10 Hz."""
    PERIOD = 0.1

    def __init__(self, rng: np.random.Generator, reach: float = 4.0):
        self.rng, self.reach = rng, reach
        x, y = np.meshgrid(np.tan(np.radians(36)) * np.linspace(-1, 1, 33)[1::2], np.tan(np.radians(27)) * np.linspace(-1, 1, 25)[1::2])
        x, y = x[:, :16].ravel(), y[:, :16].ravel()
        self.centre = np.stack([x, y, np.ones(len(x))], -1)

    def scan(self, cam: Pose, world: Obstacles, people):
        length = np.linalg.norm(self.centre, axis=1)
        axes = np.array([cam.r, cam.d, cam.f])
        t = world.cast(cam.pos, (self.centre / length[:, None]) @ axes, self.reach, people, ground=True)
        ok = np.isfinite(t) & (self.rng.random(len(t)) < 0.95)
        z = (t[ok] / length[ok]) * self.rng.normal(1, 0.01, ok.sum())
        return np.column_stack([z[:, None] * self.centre[ok], np.maximum(z * math.tan(math.radians(36)) / 16, 0.05)])
