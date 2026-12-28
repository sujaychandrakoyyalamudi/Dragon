#!/usr/bin/env python3
"""Where the ring of sensors is blind between two neighbours: prints the table for README.md, section 6.

    python tools/ring_gaps.py       needs numpy and the shared library, like python/dragon_link.py

It reads the built-in layouts, so build and run it again after every change of layouts/*.h, and put the
table into the README. Every sensor is taken to see a square of 60 x 60 degrees, turned by its roll.
Distances are from the middle of the drone. "Blind up to" is the farthest place, in that direction or up
to 20 degrees beside it, where a vertical line or a post is seen by no sensor at any height; places nearer
than NEAREST are not looked at, they are inside the drone or its propellers.
"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "python"))
import dragon_link as dl  # noqa: E402

HALF = math.tan(math.radians(30))
NEAREST, FARTHEST = 0.25, 10.0      # m


def heights(m, x, y):
    """Highest and lowest point (z, metres, down) that one sensor sees of vertical lines at x, y.
    It sees nothing of a line for which the first is the larger one."""
    yaw, roll = math.radians(m.yaw_cdeg / 100), math.radians(m.roll_cdeg / 100)
    dx, dy = x - m.x_mm / 1000, y - m.y_mm / 1000
    edge = HALF * (dx * math.cos(yaw) + dy * math.sin(yaw))
    right = dy * math.cos(yaw) - dx * math.sin(yaw)
    high, low = np.full(x.shape, -np.inf), np.full(x.shape, np.inf)
    # in the picture's own axes: |right * a + down * b| <= edge, for its columns and for its rows
    for a, b in ((math.cos(roll), math.sin(roll)), (-math.sin(roll), math.cos(roll))):
        if abs(b) < 1e-9:
            gone = np.abs(right * a) > edge
            high, low = np.where(gone, np.inf, high), np.where(gone, -np.inf, low)
        else:
            ends = (-edge - right * a) / b, (edge - right * a) / b
            high, low = np.maximum(high, np.minimum(*ends)), np.minimum(low, np.maximum(*ends))
    high = np.where(edge > 0, high, np.inf)
    return high + m.z_mm / 1000, low + m.z_mm / 1000


def seen(mounts, x, y):
    return np.any([np.less_equal(*heights(m, x, y)) for m in mounts], axis=0)


def blind_up_to(mounts, bearing, radius):
    b, r = np.meshgrid(np.radians(np.arange(bearing - 20, bearing + 20.05, 0.1)), np.arange(NEAREST, FARTHEST, 0.01))
    side = np.array([-1, 0, 1]).reshape(3, 1, 1) * radius       # both edges of the post and its middle
    s = np.any(seen(mounts, r * np.cos(b) - side * np.sin(b), r * np.sin(b) + side * np.cos(b)), axis=0)
    return max(r[~s], default=0)


def band(mounts, bearing, distance):
    """(cm above, cm below the drone's middle) at the best of all sensors"""
    b = math.radians(bearing)
    found = [heights(m, np.array(distance * math.cos(b)), np.array(distance * math.sin(b))) for m in mounts]
    high, low = min(found, key=lambda h: h[0] - h[1])
    return (round(-100 * float(high)), round(100 * float(low))) if high <= low else (0, 0)


def words(blind):
    if blind > FARTHEST - 0.1:
        return "no end"
    return f"{blind:.2f} m" if blind else f"under {NEAREST} m"


def main():
    print("  | Drone | Between the sensors, at | A line: blind up to | A post of 10 cm: blind up to | "
          "Seen at 1 m | At 2 m |")
    print("  |" + "---|" * 6)
    for drone in "SL":
        ring = [m for m in dl.DragonLink(drone).config().mount if m.flags & dl.MOUNT_FACES]
        for right in (30, 90, 150):
            both = (right, 360 - right)         # the worse of the two sides counts
            line, post = (max(blind_up_to(ring, b, radius) for b in both) for radius in (0, 0.05))
            near, far = (min((band(ring, b, d) for b in both), key=sum) for d in (1, 2))
            print(f"  | Dragon-{drone} | {both[0]} and {both[1]} degrees | {words(line)} | {words(post)} | "
                  f"+{near[0]} to -{near[1]} cm | +{far[0]} to -{far[1]} cm |")


if __name__ == "__main__":
    main()
