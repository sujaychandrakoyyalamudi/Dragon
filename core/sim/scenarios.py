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
from vehicle import DRAGON_L, DRAGON_S, PointMass  # noqa: E402
from world import LENSES, Cradle, Depth, Detector, Looks, Obstacles, Person, Ring, Scanner, camera_pose, in_sight, true_box  # noqa: E402

CONTROL_DT = 0.05
LOCK_AT = 1.0           # s, when the user taps on himself
DRIFT = 0.06            # m/s, steadily towards an obstacle: a little more than the sideways drift that every flight has (vehicle.py)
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
    gale: tuple             # mean wind, turbulence, gust peak in the wind scenario: what the drone is rated for (sim/README.md)


S = Size("S", dc.VEHICLE_S, DRAGON_S, "1x", 5.0, 2.5, (3, 0.2), (7, 0.18, 3))
L = Size("L", dc.VEHICLE_L, DRAGON_L, "1x", 14.0, 5.0, (6, 0.2), (13, 0.18, 4))       # rated for its LiPo pack, flown with the mass of the Li-ion pack (rated for 10 m/s, gusts of 14)
SIZES = {"S": S, "L": L}

# What sees obstacles besides the phone's depth, which comes with the 1x lens.
GEAR = {"scanner": "the standard: scanner, no ring", "scanner+ring": "scanner and ring", "ring": "scanner and ring; the scanner fails after 12 s"}


def by(size: Size, small, large):
    return small if size.key == "S" else large


@dataclass(frozen=True)
class Scenario:
    name: str
    text: str
    seconds: float                      # or (S, L)
    path: tuple                         # subject: ((t, (speed, heading deg)), ...); heading 0 = away from the vehicle's start; speed (S, L) or one for both
    shot: dict = field(default_factory=dict)        # arguments of dragon_core.shot; distances in shares of Size.distance/height
    start: tuple = (1.0, 1.0)           # distance and height at the start, in shares of the shot's
    slope: float = 0.0                  # rise per metre walked in the direction 0
    posture: tuple = ((0, "stand"),)
    weave: float = 0.0
    hidden: tuple = ()                  # ((from, to), ...) subject behind a tree
    passers: tuple = ()                 # ((time, offset n, offset e, speed, heading, later changes as in path ...), ...) relative to the subject at that time;
                                        # or size -> such a tuple
    under: float | None = None          # a second person stays under the drone, so many m beside the beam of its rangefinder, and never comes into the picture
    looks: str | None = None            # see Looks; this scenario is flown with it whatever the run is for
    windy: bool = False
    wind: tuple | None = None           # (direction it blows from, 0 = from ahead, 90 = from the right; m/s for S and for L, one per seed)
    drift: float | None = None          # direction as for the wind (0 = ahead, 90 = to the right) in which its position drifts away under it, with DRIFT
    miss: float = 0.05
    aside: float | None = None          # s when somebody who stood right below the drone steps aside
    settle: float = 8.0                 # s after the lock before framing is judged
    hard: bool = False                  # runner, gale ...: wider limits for framing
    lost: bool = False                  # the subject never comes back; judged on what the drone does then
    # Obstacles, for a size: (cylinders, boxes) as in world.Obstacles, but x ahead and y to the right of where the person starts.
    world: Callable | None = None
    careful: bool = False               # careful mode with sensors also without obstacles; else the owner has declared an open field
    gear: str | None = None             # key of GEAR that this scenario is flown with whatever the run is for
    dim: bool = False                   # overcast, shade or dusk: the scanner sees 10 m instead of 6 m, the ring 0.8 m instead of 0.3 m
    ceiling: tuple | None = None        # m that the owner of S and of L has released; None = the core's default
    takeoff: bool = False               # begins on the ground with the flight controller's take-off
    fails: float | None = None          # s after the lock when the scanner falls silent
    actions: tuple = ()                 # ((time after the lock, "return" | "hold" | "shot" | "next" | "plan" | ("ceiling", m for S and L)), ...)
    plan: Callable | None = None        # size -> (items, way-points as x ahead, y right, height above the start)
    limits: dict = field(default_factory=dict)      # changed fields of dr_config or dr_limits, (S, L) or one for both
    events: dict = field(default_factory=dict)      # what has to be announced: {name in EVENTS: how often, None = at least once}; nothing else may be
    needs: dict = field(default_factory=dict)       # changed limits of run_all.py, (S, L) or one for both, None = not judged; with the reason next to them
    known: dict = field(default_factory=dict)       # {size: {limit: why it is missed}}: what is not good enough yet and not going to be soon
    known_blind: dict = field(default_factory=dict) # the same when the scanner fails in every flight (--gear ring)


WALK = 1.4
RUN = (2.8, 3.8)        # Dragon-S is limited to 4 m/s and cannot follow a fast runner
EVENTS = ("ITEM", "DONE", "ARRIVED", "FAILED", "BLOCKED", "WIND", "RANGEFINDER")
STROLL = 0.8            # m/s
UNSEEN = "nothing looks there any more: what it remembers moves with the error of its position, and is forgotten after 15 s.  The app has to end the flight before"
FEET = "somebody so near that their feet are out of the picture is taken to be 1 to 2.6 m farther away"
BELOW = "nothing on the drone sees somebody below it, unless they stand in the one narrow beam of the rangefinder"


def through_the_gap(*people):
    """People who walk between the drone and a person whom it follows at a stroll, as passers: (when they are in the middle, share of the way from the
    person to the drone where they pass, m/s, from the left or not)."""
    return lambda size: tuple((t - 5, 5 * STROLL - share * size.distance, (-5 if left else 5) * speed, speed, 90 if left else 270) for t, share, speed, left in people)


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
             needs=dict(height=None)),          # ground clearance is meant to override the height that was asked for
    Scenario("runner", "S 2.8 m/s, L 3.8 m/s: stops dead, runs on to the side, turns back", 48, ((0, (0, 0)), (3, (RUN, 0)), (15, (0, 0)), (19, (RUN, 100)), (32, (RUN, 280))),
             dict(azimuth_ref=dc.AZ_FREE, distance=1.2, height=1.2), weave=0.3, hard=True),
    Scenario("occlusion", "hidden for 1 s, 2 s and 5 s while walking", 60, ((0, (0, 0)), (3, (WALK, 20))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=1, azimuth=math.pi), hidden=((14, 15), (24, 26), (38, 43)),
             needs=dict(in_frame=95.0, distance=35.0)),     # in 5 s out of sight the person walks on for 7 m: the drone stops by design and has to catch up
    Scenario("crossing", "three passers-by walk between the camera and the subject, and all look the same to the app", 50, ((0, (0, 0)), (3, (0.8, 0)), (30, (0, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=0.8, azimuth=math.pi),
             passers=((9, -1.2, -7.0, 1.4, 90), (18, -1.5, 8.0, 1.3, 270), (32, -1.1, -7.0, 1.1, 90)), looks="blank"),
    Scenario("two_pass", "two people walk one after the other between the drone and the person, at half the distance and near the drone", 45, ((0, (0, 0)), (3, (STROLL, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), passers=through_the_gap((14, 0.5, 1.3, True), (24, 0.75, 1.0, False)),
             needs=dict(distance=None, behind=15.0),      # it gives way and goes round them: that is what it is meant to do
             known=dict(S=dict(beside_towards=FEET)), known_blind=dict(S=dict(beside_towards=FEET))),
    Scenario("five_pass", "five people walk past in a loose group between the drone and the person and behind them, in both directions", 50, ((0, (0, 0)), (3, (STROLL, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi),
             passers=through_the_gap((14, 0.35, 1.2, True), (15, 0.7, 1.3, True), (16.5, 0.55, 1.0, False), (18, 0.8, 1.1, True), (19, -0.3, 1.2, False)),
             needs=dict(distance=None, behind=15.0)),
    Scenario("over_them", "the person walks past somebody who stands beside the way: the drone behind them would fly over that one", (50, 70), ((0, (0, 0)), (3, (STROLL, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), passers=((4, 6.0, 1.2, 0, 0),),
             needs=dict(distance=None, behind=15.0)),
    # From 6 m to the lowest height that a shot may ask for, 1 m (S) and 2 m (L), with a second person of 1.75 m under the drone whom the camera never sees.
    *(Scenario("head" + suffix, "asked for its lowest height with somebody right under it whom the camera never sees" + more, 45, ((0, (0, 0)),), dict(azimuth_ref=dc.AZ_FREE, distance=1, height=0.4),
               start=(1.0, (6.0, 3.0)), careful=True, ceiling=(8, 15), needs=dict(height=None, head=(0.9, 1.8)), known={k: dict(head=BELOW) for k in "SL"} if suffix != "_in_beam" else {},
               known_blind=dict(S=dict(head=BELOW, ground="the ring takes the body beside it for something above it"), L=dict(head=BELOW)) if suffix != "_in_beam" else {}, **who)
      for suffix, more, who in (("_in_beam", ": they stay in the beam of the rangefinder", dict(under=0.0)), ("_beside_beam", ", 0.3 m beside the beam of the rangefinder", dict(under=0.3)),
                                ("_still", ": they stand still, the drone wanders in the wind", dict(passers=lambda size: ((0, -size.distance, 0, 0, 0),))))),
    Scenario("gusts", "follow in the vehicle's design wind with turbulence and gusts", 70, ((0, (0, 0)), (3, (WALK, 0)), (35, (WALK, 60))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.2, height=1, azimuth=math.pi), windy=True, hard=True),
    Scenario("posing", "stands, lifts the arms, sits down, crouches", 55, ((0, (0, 0)),),
             dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), posture=((0, "stand"), (12, "arms"), (20, "stand"), (24, "sit"), (36, "stand"), (40, "crouch"), (48, "stand"))),
    Scenario("from_above", "the steepest view that the cradle allows, while the person walks, stops and walks back", 60,
             ((0, (0, 0)), (10, (1.0, 20)), (30, (0, 20)), (38, (1.0, 200))),
             dict(azimuth_ref=dc.AZ_FREE, distance=(0.72, 0.643), height=(3.0, 6.0)), start=(1.6, 0.6), settle=14.0,
             needs=dict(distance=None, person=0.8)),    # it stands off as far as the cradle's travel and the wind ask for, 0.6 m (S) outside the
                                                        # keep-out radius; when the person sets off towards it, it is 7.5 m (S) and 30 m (L) above them
    Scenario("vanish", "walks behind a building and does not come back", 45, ((0, (0, 0)), (3, (WALK, 30))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi), hidden=((15, 99),), lost=True),
)}


# ------------------------------------------------------------------------------------- scenarios with obstacles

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


def hedges(size):
    """Three hedges across the path.  They end 0.2 m below it, 0.1 m below it and 0.2 m above it."""
    first, step = by(size, (6, 8), (16, 18))
    return [], [(-size.distance, first + step * k, 80, 0.8, 0, 0, size.height + top) for k, top in enumerate((-0.2, -0.1, 0.2))]


def across_the_hedges(size):
    first, step = by(size, (6, 8), (16, 18))
    return ([dc.item(dc.ITEM_PATH, tag=1, path_first=0, path_count=1, speed=by(size, 2.5, 5.0), aim=dc.AIM_SUBJECT)],
            [(-size.distance, first + 2.6 * step, size.height)])


def poles_and_wall(size):
    poles = [(18 + 16 * k, (2.6, -2.2, 3.2, -2.8)[k % 4], 0.12, 0, 8) for k in range(16)]
    return poles, [(130, -7.5, 90, 0.4, 0, 0, 6)]


def branch(size):
    """A bough across the path at flight level."""
    h = size.height
    return [(45, 5, 0.3, 0, 12)], [(45, 1, 8, 0.12, 90, h - 0.06, h + 0.06)]


def beside(size, width, high, length=60, gap=(1.35, 2.35)):
    """Something along the right side of the hovering drone, as near as it comes to things by itself."""
    return [], [(-size.distance, by(size, *gap) + width / 2, length, width, 0, 0, high)]


def wall_beside(size):
    return beside(size, 0.4, 12)


def tree_beside(size):
    return [(-size.distance, by(size, 1.35, 2.35) + 0.2, 0.2, 0, 9)], []


def cornered(size):
    """High walls behind and on both sides of the drone."""
    d, back, side, long = size.distance, *by(size, (2.0, 2.4, 6.0), (3.2, 3.6, 12.0))
    return [], [(-(d + back), 0, 2 * side + 1, 0.4, 90, 0, 40)] + [(-(d + back) + long / 2, y, long, 0.4, 0, 0, 40) for y in (-side, side)]


def wall_near_behind(size):
    return [], [(-size.distance - by(size, 1.35, 2.35) - 0.2, 0, 60, 0.4, 90, 0, 30)]


def corner_behind(size):
    """Two walls that meet behind the drone on its right."""
    d, gap = size.distance, by(size, 1.35, 2.35) + 0.2
    return [], [(-d - gap, 0, 60, 0.4, 90, 0, 40), (-d, gap, 60, 0.4, 0, 0, 40)]


def low_hedge(size):
    return beside(size, 1.0, by(size, 1.6, 3.6), gap=(1.0, 1.0))


def car(size):
    return beside(size, 1.8, by(size, 1.5, 3.5), 4.5, (1.0, 1.0))      # for L a van that is higher


def out_and_back(size):
    """Dronie, then down again to where it began."""
    d, h = by(size, (4.0, 2.0), (10.0, 4.0))
    out = dc.shot(dc.AZ_FREE, distance=d, height=h, distance_rate=by(size, 0.9, 3.0), height_rate=by(size, 0.65, 2.0), duration=8)
    return [dc.item(dc.ITEM_SHOT, out, tag=1, duration=11), dc.item(dc.ITEM_SHOT, dc.shot(dc.AZ_FREE, distance=d, height=h), tag=2, duration=16)], []


def show_time(size):
    """The app's built-in plan (DragonKit, FlightPlan.showTime): twice from high above the person to beside them."""
    def shot(tag, seconds, frame_y=0.05, **k):
        return dc.item(dc.ITEM_SHOT, dc.shot(**k, frame_y=frame_y), tag=tag, duration=seconds)
    turn = by(size, 0.2, 0.15)
    return [shot(1, by(size, 8, 12), 0.12, azimuth_ref=dc.AZ_FREE, distance=by(size, 4, 10), height=by(size, 2, 4), distance_rate=by(size, 0.9, 3),
                 height_rate=by(size, 0.65, 2), duration=by(size, 8, 12)),
            shot(2, 2 * math.pi / turn, azimuth_ref=dc.AZ_WORLD, distance=by(size, 5.5, 15), height=by(size, 2.5, 7), azimuth_rate=turn),
            shot(3, 25, azimuth_ref=dc.AZ_COURSE, distance=by(size, 5, 13), height=by(size, 2.4, 6), azimuth=math.pi),
            shot(4, by(size, 7, 14), azimuth_ref=dc.AZ_FREE, distance=by(size, 4, 10), height=by(size, 1.5, 4), height_rate=by(size, 0.9, 2.5),
                 duration=by(size, 7, 14)),
            dc.item(dc.ITEM_RETURN, tag=5)], []


def far_out(size):
    """100 m away from the person, and back."""
    return ([dc.item(dc.ITEM_PATH, tag=1, path_first=0, path_count=1, speed=by(size, 4, 8), aim=dc.AIM_SUBJECT), dc.item(dc.ITEM_RETURN, tag=2)],
            [(-100 - by(size, 5, 9), 0, size.height)])


def film(size):
    """Dronie, half an orbit, a flight past five way-points, and back."""
    r = by(size, 1, 2.2)
    orbit = dc.shot(dc.AZ_WORLD, distance=size.distance, height=size.height, azimuth_rate=by(size, D(14), D(8)))
    dronie = dc.shot(dc.AZ_FREE, distance_rate=by(size, 0.8, 2.5), height_rate=by(size, 0.4, 1.2), duration=6)
    path = [(-6 * r, 6 * r, 3 * r), (0, 9 * r, 4 * r), (8 * r, 6 * r, 4 * r), (9 * r, -4 * r, 3 * r), (0, -8 * r, 2.5 * r)]
    return [dc.item(dc.ITEM_SHOT, dronie, tag=1, duration=8), dc.item(dc.ITEM_SHOT, orbit, tag=2, duration=12),
            dc.item(dc.ITEM_PATH, tag=3, path_first=0, path_count=5, speed=by(size, 2, 4), aim=dc.AIM_SUBJECT), dc.item(dc.ITEM_RETURN, tag=4)], path


def looks_away(size):
    """Along a line beside the person with the camera on a place behind the drone, then after the person."""
    far, reach = by(size, (5.0, 7.0), (11.0, 12.0))
    there = (-size.distance - 0.64 * reach, -0.5 * far - 0.77 * reach, 1.0)
    follow = dc.shot(dc.AZ_COURSE, distance=size.distance, height=size.height, azimuth=math.pi)
    return ([dc.item(dc.ITEM_PATH, tag=1, path_first=0, path_count=1, speed=by(size, 0.65, 1.4), aim=dc.AIM_POINT, aim_point=there),
             dc.item(dc.ITEM_SHOT, follow, tag=2, duration=60)], [(-size.distance, -far, size.height)])


def through_that_picture(size):
    """The stranger of looks_away(): walks across where the camera looks, and runs back when it turns to the person."""
    far, reach = by(size, (5.0, 7.0), (11.0, 12.0))
    x, y = -size.distance - 0.64 * reach, -0.5 * far - 0.77 * reach
    speed, ahead, heading = 1.2, 4.5, 140.0         # in the middle of the picture after so many seconds
    return ((3.0, x - speed * ahead * math.cos(D(heading)), y - speed * ahead * math.sin(D(heading)), speed, heading, (11.0, (3.0, heading + 180))),)


def lost_film(size):
    follow = dc.shot(dc.AZ_COURSE, distance=size.distance, height=size.height, azimuth=math.pi)
    return [dc.item(dc.ITEM_SHOT, dc.shot(dc.AZ_FREE, hold=1), tag=1, duration=12), dc.item(dc.ITEM_SHOT, follow, tag=2, duration=60)], []


FOLLOW = dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=math.pi)
HOLD = dict(hold=1)
WAITS = "with the wind from behind the way round a trunk nothing sees that way: the drone waits, the camera stays on the person, who walks on"
STANDS = "nothing sees what is behind it, so it does not get out of the way: it stands still, does not come down either, and the person walks up to it or under it"
RUNS_AWAY = "a leaning vehicle's scan plane sees less far, so into a headwind it follows at its speed cap and a runner gets away"
UP_TO_IT = ((0, (0, 0)), (3, ((0.5, 1.625), 180)), (11, (0, 180)))      # the person walks up to 1 m from it, then stands still
HIDES = "hides the legs of a person behind it, who is then taken to be smaller or farther away"
DRIFTED = "after 10 s of drift, and more so with a person on the other side, less than the planned gap is left when the scanner fails"
ROUND_THE_CORNER = ((0, (0, 0)), (2, (WALK, 0)), (22, (WALK, 90)), (31, (0, 90)))
OBSTACLE_SCENARIOS = {s.name: s for s in (
    Scenario("trees", "follow along a path with trunks on alternating sides", 60, ((0, (0, 0)), (3, (1.1, 0)), (48, (0, 0))), FOLLOW, world=tree_row,
             needs=dict(distance=35.0), known={k: dict(distance=WAITS) for k in "SL"}),
    Scenario("wall_behind", "drone leads, flying backwards into a wall; the person stops in front of it", 45,
             ((0, (0, 180)), (3, (1.0, 180)), (18, (0, 180))), dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=1, azimuth=0.0), world=wall_behind,
             known_blind={k: dict(person=STANDS) for k in "SL"}),
    Scenario("pillar", "come back with a pillar in the way", 45, ((0, (0, 0)),), HOLD, start=(2.1, 1.0), world=pillar, actions=((3, "return"),),
             events=dict(ARRIVED=1, BLOCKED=(0, 1)), needs=dict(in_frame=90.0),     # it may have to stop and look; and on the way round the camera looks for a moment where it flies
             known_blind={"S": dict(obstacle="it then hovers beside the pillar, and " + UNSEEN)}),
    Scenario("corner", "person walks round a building and is lost; come back", 90, ROUND_THE_CORNER, HOLD, world=building, actions=((29, "return"),),
             events=dict(ARRIVED=1)),
    Scenario("trap", "come back out of a dead end", 90, ((0, (0, 0)),), HOLD, start=(1.7, 1.0), world=trap, actions=((3, "return"),),
             events=dict(ARRIVED=1, BLOCKED=(0, 1)), needs=dict(person=0.8),    # S has 0.6 m to spare between the fence and the person: the fence comes first
             known={"L": {m: "leaning into the wind its scan plane looks over the fence on that side, so in some winds it takes more than these 86 s to find the way out" for m in ("arrival", "events", "in_frame")}}),
    # They stay right below a drone that would have to climb over the walls to get away.
    Scenario("cornered", "walls on three sides of the drone, the person walks up and stays right below it for 45 s", 70,
             ((0, (0, 0)), (2, (((5 - 0.2) / 9, (14 - 0.2) / 9), 180)), (11, (0, 180)), (56, (1.0, 0))), dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), start=(1.0, 2.0),
             world=cornered, ceiling=(8, 15), aside=56.0, events=dict(BLOCKED=(0, 2)), needs=dict(person=None, in_frame=None, picture=None, range=None),         # they walk under it
             known_blind={k: dict(obstacle=UNSEEN) for k in "SL"}),
    # Hovering while the position drifts.  "blind": the scanner fails 2 s after the lock.
    *(Scenario(name + suffix, f"hovers {text} for 70 s while its position drifts that way at {DRIFT * 100:.0f} cm/s{more}", 74, ((0, (0, 0)),), HOLD, world=world, drift=90, fails=fails,
               # The hedge or the car comes in from the side and then is right below, 0.9 m (S) and 1.4 m (L) under it at the start; the height drifts
               # as well, by up to 0.5 m in a minute.  L then keeps its 2 m above the top, which is 0.6 m more than has been released.
               needs=dict(ground=(0.7, 1.1), obstacle=(0.45, 0.9), over_ceiling=(0.5, 1.4)) if low else {},
               known={k: dict(obstacle=UNSEEN) for k in "SL"} if fails and not low else {"S": dict(range="what is below " + HIDES)} if low else {},
               known_blind={"L": dict(obstacle=UNSEEN)} if low else {k: dict(obstacle=UNSEEN, time_left=DRIFTED) for k in "SL"})
      for name, text, world, low in (("by_wall", "beside a wall", wall_beside, False), ("by_tree", "beside a tree", tree_beside, False),
                                     ("by_hedge", "beside a low hedge", low_hedge, True), ("by_car", "beside a car (S) or a van (L)", car, True))
      for suffix, more, fails in (("", "", None), ("_blind", ", and the scanner fails", 2.0))),
    *(Scenario("between" + suffix, "between a wall and a person who stands 1 m away, 70 s, while its position drifts to the wall" + more, 82, UP_TO_IT,
               dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), start=(1.0, 2.4), world=wall_near_behind, ceiling=(8, 16), drift=180, fails=fails,
               needs=dict(person=None, in_frame=None, picture=None, range=None),        # they walk under it
               known={k: dict(obstacle=UNSEEN) for k in "SL"} if fails else {}, known_blind={k: dict(obstacle=UNSEEN, time_left=DRIFTED) for k in "SL"})
      for suffix, more, fails in (("", "", None), ("_blind", ", and the scanner fails", 2.0))),
    # Every way out of a corner leads nearer to some place on one of the walls.
    Scenario("in_corner", "in a corner of two walls, with a person who stands 1 m away, 70 s, while its position drifts into the corner", 82, UP_TO_IT,
             dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), start=(1.0, 2.4), world=corner_behind, ceiling=(8, 16), drift=135,
             needs=dict(person=None, in_frame=None, picture=None, range=None), known_blind={k: dict(obstacle=UNSEEN, time_left=DRIFTED) for k in "SL"}),
    *(Scenario("under" + suffix, f"hovers {high} m (S) or {2 * high} m (L) high with a failed scanner while the person stands {near} m beside the point below for a minute{more}, then steps aside", 84,
               ((0, (0, 0)), (2, (((5 - near) / 9, (14 - near) / 9), 180)), (11, (0, 180)), (71, (1.0, 90)), (77, (0, 90))), HOLD, start=(1.0, high / 2.5), careful=True, ceiling=(8, 16), fails=3.0, aside=71.0,
               needs=dict(person=None, in_frame=None, picture=None, range=None))        # they walk under it
      for suffix, near, high, more in (("", 0.5, 5.0, ""), ("_close", 0.1, 4.0, " and in the beam of the rangefinder"), ("_side", 1.0, 5.0, ""))),
    Scenario("steep", "in careful mode ahead of a hiker on a 45 % slope: the hill rises behind the drone like a wall", 50, ((0, (0, 0)), (3, (0.8, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1, height=0.6, azimuth=0.0), start=(1.0, 1.6), slope=0.45, settle=16.0, careful=True, dim=True, ceiling=(8, 16),
             needs=dict(height=None, person=0.99),          # as in lead_uphill; it passes them at the edge of its circle
             known={k: dict(distance="it knows the slope only along the line to the person: beside that it takes the hill for a wall, and stays beside and behind them") for k in "SL"}),
    Scenario("cage", "come back out of a closed cage: impossible", 90, ((0, (0, 0)),), HOLD, start=(1.8, 1.0), world=cage, actions=((3, "return"),),
             ceiling=(8, 8), events=dict(BLOCKED=None, FAILED=(0, 1)), needs=dict(in_frame=90.0),    # it looks for a way out where the person is not
             known_blind={"S": dict(obstacle="nothing sees the fence any more, and in 80 s of waiting it drifts towards it with the error of its position")}),
    Scenario("hedge", "come back over a long hedge", 90, ((0, (0, 0)),), HOLD, start=(2.1, 1.0), world=hedge, actions=((3, "return"),), ceiling=(8, 15),
             events=dict(ARRIVED=1), known={"S": dict(range="the hedge " + HIDES)}),
    Scenario("film", "flight plan: dronie, half an orbit, five way-points, return; 8 m (S) and 15 m (L) of height released", 140, ((0, (0, 0)), (12, (0.4, 60)), (30, (0, 60))),
             HOLD, plan=film, actions=((2, "plan"),), careful=True, ceiling=(8, 15), events=dict(ITEM=4, DONE=1, ARRIVED=1),
             needs=dict(in_frame=None, picture=None)),      # where the wind keeps the scanner from seeing the way, the camera looks along it
    Scenario("film_scanner_fails", "the same plan; the scanner falls silent during the half orbit", 110, ((0, (0, 0)), (12, (0.4, 60)), (30, (0, 60))), HOLD, plan=film,
             actions=((2, "plan"),), careful=True, ceiling=(8, 15), fails=15.0, events=dict(ITEM=2, ARRIVED=1),
             needs=dict(person=0.9)),           # without the scanner it does not back away from the person into what it cannot see
    Scenario("rocket", "straight up in careful mode: stops at the ceiling, goes on when the owner releases 7 m (S) and 20 m (L)", 40, ((0, (0, 0)),),
             dict(azimuth_ref=dc.AZ_FREE, distance=(0.8, 0.72), height=(0.6, 0.8), height_rate=1), careful=True, actions=((12, ("ceiling", (7, 20))),),
             needs=dict(height=None)),          # the ceiling decides about it
    Scenario("show_time", "the app's built-in plan with 8 m (S) and 40 m (L) of height released: dronie, once round, follow, rocket, back", 200,
             ((0, (0, 0)), (60, (0.5, 60)), (80, (0, 60))), HOLD, start=(0.8, 0.8), careful=True, plan=show_time, actions=((2, "plan"),), ceiling=(8, 40),
             events=dict(ITEM=5, DONE=1, ARRIVED=1), needs=dict(height=None, picture=(8.0, 15.0))),     # it sinks slowly, and Dragon-L nods most of the time
    Scenario("out_and_back", "dronie under the ceiling in careful mode, and down again to where it began", 40, ((0, (0, 0)),),
             dict(azimuth_ref=dc.AZ_FREE, distance=(0.8, 0.72), height=0.8), careful=True, plan=out_and_back, actions=((4, "plan"),), events=dict(ITEM=2, DONE=1)),
    *(Scenario(name, f"in careful mode the person walks along the edge of the area that is set for the drone, {text}", 52,
               ((0, (0, 0)), (3, (WALK, -30)), (24.5, (WALK, 90)), (46, (0, 90))), FOLLOW, careful=True, gear=gear, limits=dict(max_radius_from_home=(26, 33)),
               needs=dict(distance=(75, 35)))       # the place behind the person lies outside for a while; in open field it is 59 % (S) and 11 % (L)
      for name, text, gear in (("edge", "no ring fitted", "scanner"), ("edge_ring", "with the ring", "scanner+ring"))),
    Scenario("walks_at_it", "in careful mode the drone comes down from high up while the person walks at it", 40, ((0, (0, 0)), (3, (1.0, 180)), (28, (0, 180))),
             dict(azimuth_ref=dc.AZ_FREE, distance=1, height=1), start=(1.6, 3.0), careful=True, ceiling=(8, 16),
             needs=dict(height=None),           # nothing looks down there: it takes its time
             known_blind={k: dict(person=STANDS) for k in "SL"}),
    Scenario("takeoff", "take-off in careful mode, then follow", 40, ((0, (0, 0)), (14, (1.2, 0))), FOLLOW, careful=True, takeoff=True, settle=14.0,
             needs=dict(ground=None, distance=25.0)),   # it begins on the ground
    Scenario("downwind", "100 m out and back in careful mode, on the way back the wind blows from behind", 260, ((0, (0, 0)),), HOLD, careful=True,
             plan=far_out, actions=((2, "plan"),), wind=(180, (4, 7, 2, 6, 5), (4, 8, 12, 6, 10)), events=dict(ITEM=2, DONE=1, ARRIVED=1),
             needs=dict(in_frame=None, picture=None, over_ceiling=1.0)),    # looks along the way where it must; 100 m away it knows the person's height less well
    Scenario("looks_away", "flies along beside the person with the camera on something else, a stranger walks through that picture, then on after the person", 45,
             ((0, (0, 0)), (16, (1.0, 60))), HOLD, plan=looks_away, passers=through_that_picture, actions=((2, "plan"),), events=dict(ITEM=2),
             needs=dict(in_frame=None, picture=None, astray=1.0)),
    Scenario("lost_film", "person walks behind a building during a shot of the plan", 80, ROUND_THE_CORNER, HOLD, plan=lost_film, world=building, actions=((2, "plan"),),
             hidden=((25, 42),), events=dict(ITEM=2, ARRIVED=1)),
    # On its way down it passes over what it has not seen with 0.5 m to spare, less the error of the scanner.
    *(Scenario(f"hedges_{name}", f"planned path over three hedges that end at the height of the path, {text}", 120, ((0, (0, 0)),), HOLD, world=hedges,
               plan=across_the_hedges, actions=((2, "plan"),), wind=wind, ceiling=(8, 15), events=dict(ITEM=1, DONE=1),
               needs=dict(in_frame=None, picture=None, range=None, ground=None, obstacle=(0.4, 0.8)))     # behind the first hedge the person is out of sight
      for name, text, wind in (("tailwind", "wind from behind", (270, (5, 4, 3, 2, 6), (8, 5, 4, 3, 6))),
                               ("headwind", "wind from ahead", (90, (5, 4, 3, 2, 6), (8, 5, 4, 3, 6))),
                               ("light_wind", "light wind from any side", None))),
    Scenario("poles_run", "follow a runner (S 2.8 m/s, L 5 m/s) past poles and along a wall in dim light", 50, ((0, (0, 0)), (3, ((2.8, 5.0), 0)), (40, (0, 0))),
             dict(azimuth_ref=dc.AZ_COURSE, distance=1.1, height=1, azimuth=math.pi), world=poles_and_wall, hard=True, dim=True,
             needs=dict(distance=35.0), known={"S": dict(distance=RUNS_AWAY), "L": dict(distance=RUNS_AWAY, picture=RUNS_AWAY, range=RUNS_AWAY)}),
)}


def shot_for(sc: Scenario, size: Size) -> dc.Shot:
    a = dict(sc.shot)
    for key, unit in (("distance", size.distance), ("height", size.height)):
        if key in a:
            a[key] = unit * (by(size, *a[key]) if isinstance(a[key], tuple) else a[key])
    if "azimuth_rate" in a:
        a["azimuth_rate"] = D(14) if size.key == "S" else D(8)      # 26 s and 45 s for a full circle
    if "distance_rate" in a:
        a["distance_rate"], a["height_rate"] = (0.8, 0.5) if size.key == "S" else (2.5, 1.5)
    elif "height_rate" in a:
        a["height_rate"] = 0.9 if size.key == "S" else 2.5
    return dc.shot(**a)


def point_mass(sc: Scenario, size: Size, seed: int) -> PointMass:
    """The fast vehicle model, hovering in the wind of the scenario."""
    vehicle = PointMass(size.frame, position=(0, 0, -10), yaw=0.6, seed=seed)
    if sc.drift is not None:
        vehicle.creep = (DRIFT * math.cos(0.6 + D(sc.drift)), DRIFT * math.sin(0.6 + D(sc.drift)))
    blow(sc, size, vehicle, seed)
    return vehicle


def blow(sc: Scenario, size: Size, vehicle, seed: int) -> None:
    wind, turbulence, *gust = size.gale if sc.windy else size.breeze
    way = seed * 77
    if sc.wind:
        way, speeds = math.degrees(vehicle.state.t_yaw) + sc.wind[0], by(size, *sc.wind[1:])
        wind = speeds[(seed - 1) % len(speeds)]
    vehicle.set_wind(wind, way % 360, turbulence)
    for start, seconds, side in ((14, 3, 0), (26, 1.5, 90), (38, 6, 0), (52, 3, -90)) if sc.windy else ():
        vehicle.add_gust(gust[0], seconds, start, (seed * 77 + side) % 360)


def configure(sc: Scenario, size: Size, gear: str = "scanner") -> dc.Config:
    """What the app would tell the core."""
    gear = sc.gear or gear
    cfg = dc.vehicle_config(size.config)
    cfg.limits.max_radius_from_home = 300      # open country: the app moves the flight controller's fence along
    cfg.limits.max_tilt = size.frame.lean_max  # what the flight controller is set to
    cfg.careful = int(sc.careful or sc.world is not None)
    cfg.scan_range = 10.0 if sc.dim else 6.0
    cfg.sense_range = 0.0 if gear == "scanner" else 0.8 if sc.dim else 0.3
    cfg.depth_range = 4.0 if size.lens == "1x" else 0.0
    if sc.ceiling:
        cfg.careful_ceiling = by(size, *sc.ceiling)
    for key, value in sc.limits.items():
        setattr(cfg if hasattr(cfg, key) else cfg.limits, key, by(size, *value) if isinstance(value, tuple) else value)
    return cfg


def fly(sc: Scenario, size: Size, vehicle, seed: int = 1, config: dc.Config | None = None, gear: str = "scanner", looks: str = "app") -> dict:
    """Run a scenario.  Returns columns sampled at 20 Hz; everything about people and distances is truth."""
    gear = sc.gear or gear
    rng = random.Random(seed * 7919 + 17)
    noise = np.random.default_rng(seed)
    cfg = config or configure(sc, size, gear)
    core = dc.Core(cfg)
    shot, lens = shot_for(sc, size), LENSES[size.lens]
    d0 = (shot.distance if math.isfinite(shot.distance) else size.distance) * sc.start[0]
    h0 = 0.0 if sc.takeoff else (shot.height if math.isfinite(shot.height) else size.height) * (by(size, *sc.start[1]) if isinstance(sc.start[1], tuple) else sc.start[1])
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
    ring = Ring(noise, cfg.sense_range, size.frame.ring) if cfg.careful and "ring" in gear else None
    scanner = Scanner(noise, cfg.scan_range, size.frame.scanner) if cfg.careful else None
    depth = Depth(noise) if cfg.careful and size.lens == "1x" else None
    fails = LOCK_AT + (12.0 if gear == "ring" else sc.fails if sc.fails is not None else math.inf)
    # s from the measurement until the core has it.  Ring: exposure, waiting to be read, Bluetooth, as measured on the Link board.
    age = {0: (0.16, 0.29), 3: (0.05, 0.13), 1: (0.05, 0.15)}
    actions = sorted(sc.actions)

    def act(what, t):
        if what == "plan":
            items, points = sc.plan(size)
            datum = s.n - s.t_n, s.e - s.t_e, s.d - s.t_d       # the app knows places in the autopilot's coordinates
            in_ned = lambda x, y, h: (*(a + b for a, b in zip(place(x, y), datum)), -(base + h) + datum[2])     # noqa: E731
            for i in items:
                if i.aim == dc.AIM_POINT:
                    i.aim_point = dc.Vec3(*in_ned(i.aim_point.x, i.aim_point.y, i.aim_point.z))
            assert core.set_plan(items, [in_ned(*p) for p in points]) == 0
            core.plan_start(t)
        elif what == "next":
            core.plan_next()
        elif what[0] == "ceiling":
            cfg.careful_ceiling = by(size, *what[1])
            core.set_config(cfg)
        else:
            core.set_mode({"shot": dc.MODE_SHOT, "return": dc.MODE_RETURN, "hold": dc.MODE_HOLD}[what])

    def above():
        """Height above what is under the vehicle: the ground, or a roof.  The rangefinder sees it."""
        if not obstacles:
            return -s.t_d - terrain(s.t_n, s.t_e)
        return float(obstacles.cast((s.t_n, s.t_e, s.t_d), np.array([[0.0, 0.0, 1.0]]), 200, ground=True)[0])

    def beam(up):
        """Where the beam of the rangefinder, which leans with the vehicle, passes the height `up`."""
        r, p, y = s.t_roll, s.t_pitch, s.t_yaw
        far = (-s.t_d - up) / (math.cos(r) * math.cos(p))
        return (s.t_n + far * (math.cos(r) * math.sin(p) * math.cos(y) + math.sin(r) * math.sin(y)),
                s.t_e + far * (math.cos(r) * math.sin(p) * math.sin(y) - math.sin(r) * math.cos(y)))

    def rangefinder():
        """What it measures, as a height: that above the ground or a roof, or above the head of somebody who stands in its beam."""
        in_beam = [q for q in people if math.dist(beam(q.up + q.height), (q.n, q.e)) < 0.2]
        return min([above()] + [-s.t_d - q.up - q.height for q in in_beam])

    def world_path(path):
        return [(t, (by(size, *v) if isinstance(v, tuple) else v, h + math.degrees(yaw0))) for t, (v, h) in path]

    people = [Person(origin, world_path(sc.path), terrain, height=rng.gauss(1.76, 0.03), posture=sc.posture, posture_time=rng.uniform(0.6, 2.5), weave=sc.weave)]
    if sc.under is not None:
        people.append(Person((s.t_n, s.t_e), world_path(((0, (0, 0)),)), terrain, height=1.75))
    waiting = sorted(sc.passers(size) if callable(sc.passers) else sc.passers)
    detector = Detector(rng, lens, sc.miss)
    app = Looks(sc.looks or looks, LOCK_AT + 3.0, random.Random(seed + 500))
    cradle = Cradle(rng, (cfg.limits.cam_elevation_min, cfg.limits.cam_elevation_max))
    fps = rng.choice((15, 20, 30))
    latency = rng.uniform(0.06, 0.14)
    clock_error = rng.gauss(0, 0.01)        # telemetry against video time stamps
    imu_bias = (rng.gauss(0, D(0.4)), rng.gauss(0, D(0.4)))
    to_core: deque = deque()                # (arrival, call) in order of arrival per kind
    frames: deque = deque()
    commands: deque = deque()
    # The user has the person in the picture when he taps on him, but not always the feet: the camera looks a little too high.
    elevation_cmd = 0.15 if sc.takeoff else min(-0.2, 0.1 - math.atan2(h0 - 0.9, d0))
    cradle.tilt = elevation_cmd - s.t_pitch
    base0 = s.t_d
    due = dict(frame=0.0, telemetry=0.0, imu=0.0, control=0.0, ring=0.0, depth=0.03)
    locked = False
    associated = -1
    log: dict[str, list] = {k: [] for k in (
        "t status dist height want_dist want_height x y inside visible true_n true_e veh_n veh_e est_n est_e est_sigma acc agl roll tilt "
        "yaw_rate speed flags wrong range_err vel_err valid cmd_n cmd_e cmd_up image_h est_vn est_ve est_h alt true_alt over_land clear mode item phase events eta stored ceiling nobody "
        "beside known towards head down").split()}
    ref = dict(dist=None, height=None, t=0.0)
    top, rate, braking = size.frame.takeoff
    climb = min(top, cfg.careful_ceiling if cfg.careful else math.inf) if sc.takeoff else 0.0     # the app never asks for more
    flown = False           # the take-off is over
    last_cmd = None
    met: dict = {}          # person -> pictures in a row, time of the last one, and when the core had three of them
    expected = math.nan, math.nan   # where in the picture the core expects the person
    clear = math.inf        # smallest distance between the vehicle and an obstacle since the last row

    seconds = by(size, *sc.seconds) if isinstance(sc.seconds, tuple) else sc.seconds
    while (t := vehicle.state.t - t0) < seconds:
        s = vehicle.step()
        t = s.t - t0
        for p in people:
            p.step(t, dt)
        if sc.under is not None:
            q = people[1]
            n, e = beam(q.up + q.height)
            q.n, q.e = n - sc.under * math.sin(s.t_yaw), e + sc.under * math.cos(s.t_yaw)
        while waiting and t >= waiting[0][0]:
            _, dn, de, speed, heading, *later = waiting.pop(0)
            q = people[0]
            people.append(Person((q.n + dn * cy - de * sy, q.e + dn * sy + de * cy), world_path(((0, (speed, heading)), *later)), terrain, height=rng.gauss(1.72, 0.08)))
        while commands and commands[0][0] <= t:
            _, elevation_cmd, v, yaw_rate = commands.popleft()
            if v:
                vehicle.send_velocity_yaw(*v, yaw_rate=yaw_rate)
        if climb and not flown:
            left = climb - (base0 - s.t_d)
            flown = left < 0.1 and abs(s.t_vd) < 0.1
            vehicle.send_velocity_yaw(0, 0, -min(rate, math.sqrt(braking * max(left, 0)), max(left, 0)), yaw_rate=0)
        tilt = cradle.step(t, dt, elevation_cmd, s.t_pitch)
        cam = camera_pose((s.t_n, s.t_e, s.t_d), s.t_roll, s.t_pitch, s.t_yaw, tilt, size.frame.lens)
        if obstacles:
            clear = min(clear, obstacles.clearance((s.t_n, s.t_e, s.t_d), cfg.vehicle_radius, size.frame.low, size.frame.scanner + 0.02))
        while actions and locked and t >= LOCK_AT + actions[0][0]:
            act(actions.pop(0)[1], t)

        if t >= due["telemetry"]:           # 25 Hz over Bluetooth
            due["telemetry"] += 0.04
            agl = rangefinder() + rng.gauss(0, 0.03)
            reach = 5.0 if size.key == "S" else 10.0        # RNGFND1_MAX
            to_core.append((t + rng.uniform(0.02, 0.05), "vehicle", (
                t + clock_error, (s.n, s.e, s.d), (s.vn, s.ve, s.vd), s.roll, s.pitch, s.yaw, agl if 0 <= agl < reach else math.nan, 1, int(not climb or flown))))
        if t >= due["imu"]:
            due["imu"] += 0.02
            to_core.append((t + 0.005, "camera", (t, cam.elevation + imu_bias[0] + rng.gauss(0, 0.002), cam.roll + imu_bias[1] + rng.gauss(0, 0.002))))
        reports = []
        if ring and t >= due["ring"]:
            due["ring"] += Ring.PERIOD
            reports.append((0, dc.FRAME_BODY, t, ring.scan(s, obstacles, people)))
        if scanner and t < fails and (turn := scanner.step(t, dt, s, obstacles, people)):
            reports.append((3, dc.FRAME_BODY, *turn))
        if depth and t >= due["depth"]:
            due["depth"] += Depth.PERIOD
            reports.append((1, dc.FRAME_CAMERA, t, depth.scan(cam, obstacles, people)))
        for source, kind, stamp, rows in reports:
            to_core.append((t + noise.uniform(*age[source]), "obstacles", (source, kind, stamp + noise.normal(0, 0.005), np.ascontiguousarray(rows))))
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
            dets = [dc.detection(*f[1:6], like, truncated=f[6]) for f, like in zip(found, app.scores(stamp, found, expected))]
            who = [f[0] for f in found]
            for i in who:
                pictures, last, since = met.get(i, (0, -math.inf, t))
                pictures = pictures + 1 if stamp - last < 0.3 else 1
                met[i] = pictures, stamp, t if pictures <= 3 else since
            if not locked:
                if stamp >= LOCK_AT and 0 in who and core.lock(stamp, dets, who.index(0)) >= 0:
                    locked = True
                    core.set_shot(t, shot)
            else:
                k = core.frame(stamp, dets)
                associated = who[k] if k >= 0 else associated
                app.learn(stamp, k, core.subject().status == dc.TRACKING)

        if t >= due["control"]:
            due["control"] += CONTROL_DT
            c = core.step(t)
            expected = c.pred_xn, c.pred_yn
            commands.append((t + 0.03, c.cam_elevation, None if climb and not flown else (c.vel.x, c.vel.y, c.vel.z) if c.valid else (0, 0, 0), c.yaw_rate if c.valid else 0))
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
            # Whom the core can know: seen in three pictures, not more than 3 s ago.  Then it needs a moment to stop.
            near = {math.hypot(p.n - s.t_n, p.e - s.t_e): p for i, p in enumerate(people) if i and i in met and met[i][0] >= 3 and t - met[i][1] < 3 and t - met[i][2] > 0.2}
            row = dict(
                t=t, status=est.status, dist=dist, height=height, want_dist=want_d, want_height=want_h, x=x, y=y,
                inside=box is not None and box.inside(lens), visible=visible, true_n=q.n, true_e=q.e, veh_n=s.t_n, veh_e=s.t_e,
                est_n=est.pos.x - s.n + s.t_n, est_e=est.pos.y - s.e + s.t_e, est_sigma=est.pos_sigma,
                acc=math.hypot(c.vel.x - last_cmd[0], c.vel.y - last_cmd[1]) / (t - last_cmd[2]) if last_cmd and t > last_cmd[2] else 0.0, agl=above(),
                roll=roll, tilt=tilt, yaw_rate=c.yaw_rate, speed=math.hypot(s.t_vn, s.t_ve), flags=c.limit_flags, wrong=associated > 0 and est.status == dc.TRACKING,
                range_err=math.hypot(est.pos.x - s.n, est.pos.y - s.e) - dist if locked else 0.0, vel_err=math.hypot(est.vel.x - v[0], est.vel.y - v[1]) if locked else 0.0,
                valid=c.valid, cmd_n=c.vel.x, cmd_e=c.vel.y, cmd_up=-c.vel.z, image_h=box.y1 - box.y0 if box else 0.0, est_vn=est.vel.x, est_ve=est.vel.y, est_h=est.pos.z - s.d, alt=-s.d, true_alt=-s.t_d, over_land=-s.t_d - terrain(s.t_n, s.t_e),
                clear=clear, mode=c.mode, item=mission.item, phase=mission.return_phase, events=c.events, eta=mission.return_eta, stored=mission.obstacle_count,
                ceiling=min(cfg.careful_ceiling, cfg.limits.max_height) if cfg.careful else cfg.limits.max_height,
                nobody=min(math.hypot(est.pos.x - s.n + s.t_n - p.n, est.pos.y - s.e + s.t_e - p.e) for p in people),
                head=min((-s.t_d - p.up - p.height for p in people if math.hypot(p.n - s.t_n, p.e - s.t_e) < cfg.vehicle_radius + 0.2), default=math.inf), down=s.t_vd,
                beside=min((math.hypot(p.n - s.t_n, p.e - s.t_e) for p in people[1:]), default=math.inf), known=min(near, default=math.inf),
                # m/s, commanded towards them within 0.9 of the circle
                towards=max(((c.vel.x * (p.n - s.t_n) + c.vel.y * (p.e - s.t_e)) / d for d, p in near.items() if 0.3 < d < 0.9 * cfg.limits.min_distance and c.valid), default=0.0))
            clear = math.inf
            last_cmd = (c.vel.x, c.vel.y, t) if c.valid else None
            for key, value in row.items():
                log[key].append(value)
    return log
