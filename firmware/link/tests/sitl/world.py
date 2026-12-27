"""A world of a few simple obstacles, and what the drone's distance sensors see in it: the scanning
LiDAR and, if fitted, the ring of 8x8 sensors.

Coordinates are north/east/down in metres. The geometry here is written independently of the
firmware (double precision, own rotation code), so that a mistake there shows up as a wrong
distance or bearing in the simulator instead of cancelling out.
"""
import math
import struct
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
    """Behaviour of one VL53L7CX as far as it matters here, after ST's data sheet (DS13865 Rev 8, tables
    20 and 21, 8 x 8 zones). The reach is the best there is: a white wall in the dark. By day it is 0.25 to
    0.5 m. The latency is an assumption until a real sensor has been measured."""
    reach_m: float = 2.0        # farthest distance reported, zones in the middle
    corner: float = 0.65        # share of it that the corner zones reach: ST's worst sensors, 1.1 to 1.7 m
    noise_m: float = 0.015      # standard deviation: a fixed part ...
    noise_rel: float = 0.01     # ... plus a share of the distance
    dropout: float = 0.10       # share of zones without a reading, new every frame (ST counts 90 % as seen)
    latency_ms: int = 60        # from the middle of the exposure until the bridge has the grid
    period_ms: int = 100

    def __post_init__(self):
        c = (np.arange(8) - 3.5) ** 2           # from the middle to the corners with the square of the distance
        self.zone_reach_m = self.reach_m * (1 - (1 - self.corner) * np.add.outer(c, c).ravel() / 24.5)

    def rays(self, mount, turned, parts=3):
        """Body-frame rays of all zones, `parts` x `parts` per zone, one metre long measured
        along the line of sight (that is the distance ST's driver reports). A board that hangs
        upside down (`turned`) delivers its zones in the opposite order."""
        step = 7.5
        offsets = (np.arange(parts) - (parts - 1) / 2) * step / parts
        out = []
        for zone in range(64):
            row, col = divmod(63 - zone if turned else zone, 8)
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
        seen = t <= self.zone_reach_m
        d = np.where(seen, t, 0.0)
        d = d + seen * rng.standard_normal(64) * (self.noise_m + self.noise_rel * d)
        mm = np.where(seen, np.maximum(np.rint(d * 1000), 0), 0).astype(int)
        status = np.where(seen, 5, 255)
        bad = rng.random(64) < self.dropout
        status = np.where(seen & bad, 4, status)    # 4 = "target consistency failed"
        return mm, status, seen.astype(int)


def _crc_table():
    table = []
    for byte in range(256):
        for _ in range(8):
            byte = (byte << 1 ^ (0x4D if byte & 0x80 else 0)) & 0xFF
        table.append(byte)
    return table


CRC = _crc_table()


@dataclass
class Lidar:
    """An LDROBOT LiDAR: points per second and noise from the maker's datasheets, packets as described
    in the development manuals. How bright returns are is an assumption: dim enough that small things
    have to be seen twice before the bridge believes them."""
    type: int = 2               # 2 = STL-27L, 3 = LD19 (DL_LIDAR_)
    points_per_ms: float = 21.6
    turns_per_s: float = 10.0
    reach_m: float = 25.0
    noise_m: float = 0.015      # standard deviation, 2 to 8 m
    light: int = 20
    ghosts: float = 0.0         # share of rays with a return that is not there ...
    ghost_m: tuple = (0.2, 12.0)    # ... at any distance in this range ...
    ghost_light: int = 29       # ... with intensities from 1 to this
    baud: int = 921600
    spin_up_ms: int = 3000      # silent for this long after power-on
    angle: float = 0.0
    time_ms: float = 0.0
    points: float = 0.0

    @classmethod
    def ld19(cls, **kw):
        return cls(**{**dict(type=3, baud=230400, points_per_ms=4.5, reach_m=12.0, noise_m=0.010, light=100,
                             ghost_light=150), **kw})

    def run(self, world, position, attitude, mount, ms, rng):
        """The bytes sent during `ms` milliseconds. attitude: body-to-NED matrix; mount: the bridge's
        LiDAR settings."""
        self.points += ms * self.points_per_ms
        packets = int(self.points // 12)
        self.points -= 12 * packets
        if packets == 0:
            return b""
        step = 0.36 * self.turns_per_s / self.points_per_ms
        angles = self.angle + step * np.arange(12 * packets)
        self.angle = (self.angle + step * 12 * packets) % 360
        bearing = np.radians(angles + mount.yaw_cdeg / 100)     # clockwise, seen from above
        rays = np.stack([np.cos(bearing), np.sin(bearing), np.zeros_like(bearing)], -1) @ attitude.T
        origin = position + attitude @ (np.array([mount.x_mm, mount.y_mm, mount.z_mm]) / 1000)
        d = world.cast(origin, rays)
        d = np.where(d <= self.reach_m, d + self.noise_m * rng.standard_normal(len(d)), 0.0)
        light = np.where(d > 0, self.light, 0)
        if self.ghosts:
            false = rng.uniform(*self.ghost_m, len(d))
            hit = (rng.random(len(d)) < self.ghosts) & ((d == 0) | (false < d))
            d = np.where(hit, false, d)
            light = np.where(hit, rng.integers(1, self.ghost_light + 1, len(d)), light)
        mm = np.clip(np.rint(d * 1000), 0, 65535).astype(int)
        out = bytearray()
        for i in range(0, len(mm), 12):
            self.time_ms += 12 / self.points_per_ms
            body = struct.pack("<BBHH", 0x54, 0x2C, round(360 * self.turns_per_s), round(angles[i] * 100) % 36000)
            body += b"".join(struct.pack("<HB", mm[k], light[k]) for k in range(i, i + 12))
            body += struct.pack("<HH", round(angles[i + 11] * 100) % 36000, int(self.time_ms) % 30000)
            crc = 0
            for byte in body:
                crc = CRC[crc ^ byte]
            out += body + bytes([crc])
        return bytes(out)
