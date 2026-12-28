#!/usr/bin/env python3
"""The battery reserve a flight needs, from how far and how high it may go.

When the pack is down to BATT_LOW_MAH the flight controller flies home by itself: back along its own path at
2 m/s, then down. From far out and high up that takes longer, so the level has to fit the fence. The parameter
files hold the level for the whole fence. A flight that stays close and low may use a lower one, if the app sets
the fence and the level together (ardupilot/README.md, rule P15).

    seconds home = radius * 1.0             a winding path is 1.5 times as long and is flown at 1.5 m/s
                 + (height - LAND_ALT_LOW_M) / WP_SPD_DN + LAND_ALT_LOW_M / 0.5
                 + 8                        turning round, the wait above home, the motor stop
    BATT_LOW_MAH = BATT_CRT_MAH + amps * seconds / 3.6, rounded up to 50, and at least 22 % of the pack

"amps" is the battery current on the way home against the pack's rated wind, with 20 % of the charge left: from
the sizing model (sizing/results/lean_vs_airspeed.json) at the rated wind (sim/results/ratings.json) plus the 2 m/s
of the return, rounded up to half an ampere. The flight simulator cannot give this number: it does not charge for
flying against wind. Below 22 % the voltage level acts anyway.

    python3 reserve.py            prints the table; "min in the air" is a hover in still air until the drone turns back
    python3 reserve.py --check    fails if a parameter file holds less than the formula asks for the whole fence
"""
from __future__ import annotations

import functools
import json
import math
import sys
from pathlib import Path

PARAMS = Path(__file__).resolve().parent.parent / "params"
REPO = Path(__file__).resolve().parents[2]
RATINGS = REPO / "sim" / "results" / "ratings.json"                 # the wind the app allows, per drone and pack
CURRENTS = REPO / "sizing" / "results" / "lean_vs_airspeed.json"    # battery current per airspeed with 20 % left
RETURN_SPEED = 2.0          # m/s over the ground on the way home (WP_SPD, RTL_SPEED_MS)
SECONDS_PER_METRE = 1.0
LAND_SPEED = 0.5            # m/s below LAND_ALT_LOW_M: ArduCopter's default, not in the files
FIXED_S = 8.0
FLOOR = 0.22
CEILING_BELOW_FENCE = 5.0   # the app stays this far under FENCE_ALT_MAX
# One file per pack that a drone is flown with: 20_batt_<drone>_<chemistry>_<mAh>.parm
PACKS = {tuple(p.stem.split("_")[2:4]): p.name for p in sorted(PARAMS.glob("20_batt_*.parm"), key=lambda p: (p.stem[8] != "s", p.stem))}
# The flight the app starts with: metres from the start, metres above it. The owner may widen it up to the fence.
SMALL = {"s": (30.0, 15.0), "l": (60.0, 40.0)}


def read(name: str) -> dict[str, float]:
    out = {}
    for line in (PARAMS / name).read_text().splitlines():
        line = line.split("#")[0].strip()
        if line:
            key, value = line.split(",")
            out[key.strip()] = float(value)
    return out


def drone_file(drone: str) -> dict[str, float]:
    return {**read("00_common.parm"), **read(f"10_dragon_{drone}.parm")}


def whole(drone: str) -> tuple[float, float]:
    """The farthest and highest place the parameter files allow the app to fly to."""
    d = drone_file(drone)
    return d["FENCE_RADIUS"] - d["FENCE_MARGIN"], d["FENCE_ALT_MAX"] - CEILING_BELOW_FENCE


def seconds_home(drone: str, radius: float, height: float) -> float:
    d = drone_file(drone)
    low = d["LAND_ALT_LOW_M"]
    return (radius * SECONDS_PER_METRE + max(height - low, 0.0) / d["WP_SPD_DN"] + min(height, low) / LAND_SPEED
            + FIXED_S)


@functools.cache
def amps(drone: str, pack: str) -> float:
    """Battery current on the way home against the pack's rated wind, with 20 % of the charge left."""
    key = f"dragon_{drone}_{pack}"
    airspeed = json.loads(RATINGS.read_text())[key]["wind_ms"] + RETURN_SPEED
    table = json.loads(CURRENTS.read_text())[key]["airspeed_ms__amps_end_of_pack"]
    if not table[0][0] <= airspeed <= table[-1][0]:
        raise ValueError(f"{key}: no battery current for {airspeed:g} m/s in {CURRENTS.name}")
    for (w0, a0), (w1, a1) in zip(table, table[1:]):
        if w0 <= airspeed <= w1:
            current = a0 + (a1 - a0) * (airspeed - w0) / (w1 - w0)
            return math.ceil(2 * current - 1e-9) / 2
    return float(table[0][1])


AMPS = {key: amps(*key) for key in PACKS}      # the app's tables are generated from this (ios/Tools/gen_tables.py)


def way_home_mah(drone: str, pack: str, radius: float, height: float) -> float:
    return AMPS[drone, pack] * seconds_home(drone, radius, height) / 3.6


def reserve_mah(drone: str, pack: str, radius: float, height: float) -> float:
    """BATT_LOW_MAH for a flight that stays within `radius` metres of the start and `height` metres above it."""
    p = read(PACKS[drone, pack])
    need = p["BATT_CRT_MAH"] + way_home_mah(drone, pack, radius, height)
    return 50.0 * math.ceil(max(need, FLOOR * p["BATT_CAPACITY"]) / 50.0 - 1e-9)


def minutes_before_return(drone: str, pack: str, level: float) -> float:
    """Minutes in the air, hovering in still air, from a full pack until the level is reached and the drone turns back."""
    to_20_percent = json.loads(CURRENTS.read_text())[f"dragon_{drone}_{pack}"]["hover_min"]
    return (1.0 - level / read(PACKS[drone, pack])["BATT_CAPACITY"]) * to_20_percent / 0.8


def main() -> int:
    bad = 0
    print(f"{'pack':<12}{'flight':<22}{'amps':>6}{'s home':>8}{'way home':>10}{'BATT_LOW_MAH':>14}{'in the file':>13}{'min in the air':>16}")
    for (drone, pack), name in PACKS.items():
        held = read(name)["BATT_LOW_MAH"]
        for label, (radius, height) in (("whole fence", whole(drone)), ("close and low", SMALL[drone])):
            level = reserve_mah(drone, pack, radius, height)
            is_whole = label == "whole fence"
            print(f"{drone.upper() + ' ' + pack:<12}{f'{radius:.0f} m out, {height:.0f} m up':<22}{amps(drone, pack):>6.1f}"
                  f"{seconds_home(drone, radius, height):>8.0f}{way_home_mah(drone, pack, radius, height):>10.0f}"
                  f"{level:>14.0f}{held if is_whole else '':>13}{minutes_before_return(drone, pack, level):>16.1f}")
            if is_whole and not level <= held <= level + 150:
                bad += 1
                print(f"  {name}: BATT_LOW_MAH {held:.0f} does not fit the formula's {level:.0f}")
    if "--check" in sys.argv:
        print(f"{bad} error(s)")
        return 1 if bad else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
