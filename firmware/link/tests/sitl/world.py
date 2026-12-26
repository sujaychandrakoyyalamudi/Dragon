"""A world of a few simple obstacles, and what the drone's 8x8 distance sensors see in it.

Coordinates are north/east/down in metres. The geometry here is written independently of the
firmware (double precision, own rotation code), so that a mistake there shows up as a wrong
distance or bearing in the simulator instead of cancelling out.
"""
import math
from dataclasses import dataclass, field

import numpy as np


class Plane:
    """The surface n.p = c with n pointing into the obstacle. Optionally only a rectangle of it:
    `half_width` to both sides of `centre`."""

    def __init__(self, normal, c, centre=None, half_width=None):
        self.n = np.asarray(normal, float) / np.linalg.norm(normal)
        self.c = float(c)
        self.half_width = half_width
        if half_width is not None:
            self.centre = np.asarray(centre, float)
            self.side = np.cross(self.n, (0.0, 0.0, 1.0))

    def cast(self, origin, rays):
        along = rays @ self.n
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (self.c - origin @ self.n) / along
            t = np.where((along > 1e-9) & (t > 0), t, np.inf)
            if self.half_width is not None:
                hit = origin + rays * np.where(np.isfinite(t), t, 0.0)[:, None]
                t = np.where(np.abs((hit - self.centre) @ self.side) <= self.half_width, t, np.inf)
        return t

    def distance(self, p):
        d = self.c - p @ self.n
        if self.half_width is None:
            return d
        beside = max(0.0, abs((p - self.centre) @ self.side) - self.half_width)
        return math.hypot(d, beside)


def wall(bearing_deg, distance, half_width=None):
    """Vertical wall square to `bearing_deg` as seen from the origin, `distance` metres away."""
    b = math.radians(bearing_deg)
    n = np.array([math.cos(b), math.sin(b), 0.0])
    return Plane(n, distance, n * distance, half_width)


def ceiling(height):
    return Plane((0.0, 0.0, -1.0), height)


GROUND = Plane((0.0, 0.0, 1.0), 0.0)


class Pillar:
    """Vertical cylinder, for example a tree trunk."""

    def __init__(self, north, east, radius):
        self.p = np.array([north, east], float)
        self.r = radius

    def cast(self, origin, rays):
        o = origin[:2] - self.p
        d = rays[:, :2]
        a = np.einsum("ij,ij->i", d, d)
        b = d @ o
        c = o @ o - self.r ** 2
        disc = b * b - a * c
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (-b - np.sqrt(np.where(disc >= 0, disc, np.nan))) / a
        return np.where((disc >= 0) & (t > 0), t, np.inf)

    def distance(self, p):
        return float(np.linalg.norm(p[:2] - self.p)) - self.r


@dataclass
class World:
    obstacles: list = field(default_factory=list)
    ground: bool = True

    def cast(self, origin, rays):
        """Distance to the first surface in units of each ray's length, inf = nothing."""
        t = np.full(len(rays), np.inf)
        for thing in self.obstacles + ([GROUND] if self.ground else []):
            t = np.minimum(t, thing.cast(origin, rays))
        return t

    def clearance(self, p):
        """From the point p to the nearest obstacle; the ground does not count."""
        return min((o.distance(p) for o in self.obstacles), default=math.inf)


def rot(roll, pitch, yaw):
    """Body (forward, right, down) to north/east/down; angles in radians."""
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


@dataclass
class Tof:
    """Behaviour of one VL53L7CX as far as it matters here. All values except the range are
    assumptions until a real sensor has been measured."""
    reach_m: float = 3.5        # farthest distance reported
    noise_m: float = 0.015      # standard deviation: a fixed part ...
    noise_rel: float = 0.01     # ... plus a share of the distance
    dropout: float = 0.05       # share of zones without a trustworthy reading, new every frame
    latency_ms: int = 60        # from the middle of the exposure until the bridge has the grid
    period_ms: int = 100

    def rays(self, mount, parts=3):
        """Body-frame rays of all zones, `parts` x `parts` per zone, one metre long measured
        along the line of sight (that is the distance ST's driver reports)."""
        step = 7.5
        offsets = (np.arange(parts) - (parts - 1) / 2) * step / parts
        out = []
        for zone in range(64):
            row, col = divmod(zone, 8)
            for up in offsets:
                for right in offsets:
                    az = math.radians((col - 3.5) * step + right)
                    el = math.radians((3.5 - row) * step + up)
                    out.append((1.0, math.tan(az), -math.tan(el)))
        r = rot(*(math.radians(a / 100) for a in (mount.roll_cdeg, mount.pitch_cdeg, mount.yaw_cdeg)))
        return np.array(out) @ r.T

    def grid(self, world, position, attitude, mount_pos, rays, rng):
        """(mm, status, targets) of one exposure. attitude: body-to-NED matrix."""
        t = world.cast(position + attitude @ mount_pos, rays @ attitude.T)
        t = t.reshape(64, -1).min(axis=1)       # the driver is set to report the closest target
        seen = t <= self.reach_m
        d = np.where(seen, t, 0.0)
        d = d + seen * rng.standard_normal(64) * (self.noise_m + self.noise_rel * d)
        mm = np.where(seen, np.maximum(np.rint(d * 1000), 0), 0).astype(int)
        status = np.where(seen, 5, 255)
        bad = rng.random(64) < self.dropout
        status = np.where(seen & bad, 4, status)    # 4 = "target consistency failed"
        return mm, status, seen.astype(int)
