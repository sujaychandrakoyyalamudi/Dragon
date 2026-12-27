#!/usr/bin/env python3
"""Fly the Dragon parameter files in ArduCopter SITL and check what they promise.

    cd ardupilot/tests && /home/user/venvs/sim/bin/python test_config_sitl.py [dragon_s] [dragon_l] [--only TEXT] [--by-hand] [--jobs N]

Uses the wind-test rig's harness (sim/harness.py) with the real parameter
files from ardupilot/params applied on top of the vehicle model, and the real
guard script. The phone flies; the simulated pocket radio on SERIAL6 is only the
stop switch, and the simulator's own receiver is switched off. The normal
functions are checked here, the failsafes in failsafe_checks.py. Every function flies in its own process, several at once.

Hardware-only settings cannot be exercised in the simulator; they are listed
in the report as "not exercised" and replaced by the simulator's stand-ins
(simulated flow sensor and rangefinder instead of the MSP ones).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim"))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))

import harness  # noqa: E402
from harness import GUIDED, Harness, SitlError, ml  # noqa: E402
from load_params import wanted  # noqa: E402

LAND, RTL, SMART_RTL, BRAKE = 9, 6, 21, 17
SHOT_SPEED = 4.0            # m/s the phone asks for in these flights
US_PER_DEG = 1000 / 120     # cradle servo: 1000 to 2000 us for 70 deg down to 50 deg up
NOT_IN_SIM = ("FRAME_", "MOT_PWM_TYPE", "SERVO_BLH_", "SERVO_DSHOT_ESC", "BRD_", "NTF_", "SERIAL1_", "SERIAL2_", "SERIAL3_",
              "SERIAL4_", "SERIAL5_", "SERIAL8_", "BATT_MONITOR",
              "BATT_AMP_PERVLT", "FLOW_TYPE", "RNGFND1_TYPE")
STAND_INS = {"FLOW_TYPE": 10, "SIM_FLOW_ENABLE": 1, "RNGFND1_TYPE": 100, "SIM_RC_FAIL": 1}


# The pack each drone is flown with here: its standard one. Dragon-S's Li-ion pack has a lean limit of its own and less
# thrust, and failsafe_checks.liion_pack flies it.
STANDARD_PACK = {"s": "lipo", "l": "liion"}


def param_set(drone: str, extra: list[str] | None = None, pack: str | None = None) -> tuple[dict, list]:
    values = wanted(drone, pack or STANDARD_PACK[drone], extra)
    skipped = sorted(k for k in values if k.startswith(NOT_IN_SIM))
    # the rig uses the rate controllers' error filter to emulate motor lag, which SITL lacks: leave it alone
    flown = {k: v for k, v in values.items() if k not in skipped and not k.endswith("_FLTE")}
    flown.update(STAND_INS)
    return flown, skipped


class Flight(Harness):
    """Harness plus what the Dragon Link board and the phone would add."""

    def __init__(self, drone: str, *, name: str = "flight", **k):
        self.servo5 = 0
        self.obstacle = None            # body-frame (x, y, z) of one obstacle point, or None for "nothing in range"
        self._last_prx = -math.inf
        self._prx = None                # MAVLink encoder with the Dragon Link board's identity
        self.modes: list[tuple[float, int]] = []
        super().__init__(drone, harness.RUNS_DIR / f"config-{drone}-{name}", **k)

    def _on_SERVO_OUTPUT_RAW(self, m) -> None:
        super()._on_SERVO_OUTPUT_RAW(m)
        self.servo5 = m.servo5_raw

    def _on_HEARTBEAT(self, m) -> None:
        super()._on_HEARTBEAT(m)
        if m.get_srcComponent() == 1 and (not self.modes or self.modes[-1][1] != m.custom_mode):
            self.modes.append((self.state.t, m.custom_mode))

    def _housekeeping(self) -> None:
        super()._housekeeping()
        t = self.state.t
        if t - self._last_prx >= 0.099:             # the scanner's data come at 10 Hz, also when it sees nothing
            self._last_prx = t
            x, y, z = self.obstacle or (20.0, 0.0, 0.0)     # 20 m is beyond max_distance: keeps the sensor "alive"
            if self._prx is None:                   # same system as the vehicle, component 196: never the phone's id
                self._prx = ml.MAVLink(self, srcSystem=1, srcComponent=ml.MAV_COMP_ID_OBSTACLE_AVOIDANCE)
            self._prx.obstacle_distance_3d_send(int(t * 1000), ml.MAV_DISTANCE_SENSOR_LASER, ml.MAV_FRAME_BODY_FRD,
                                                65535, x, y, z, 0.2, 12.0)

    def mount_pitch(self, deg: float) -> None:
        self.command(ml.MAV_CMD_DO_MOUNT_CONTROL, deg, 0, 0, 0, 0, 0, ml.MAV_MOUNT_MODE_MAVLINK_TARGETING)

    def dist_home(self) -> float:
        return math.hypot(self.state.t_n, self.state.t_e)

    def speed(self) -> float:
        return math.hypot(self.state.t_vn, self.state.t_ve)


class Report:
    def __init__(self, drone: str):
        self.drone, self.rows = drone, []

    def add(self, name: str, ok: bool, detail: str) -> None:
        self.rows.append({"check": name, "pass": bool(ok), "detail": detail})


def fly_basic(drone: str, params: dict, rep: Report) -> None:
    """No-remote arming, velocity control, stalled app, dead phone link."""
    spd = SHOT_SPEED
    with Flight(drone, name="basic", overrides=params, speedup=10) as h:
        h.wait_ready()
        h.arm()
        rep.add("arms in GUIDED over MAVLink", h.state.armed, f"armed={h.state.armed}")
        h.takeoff(3)
        rep.add("automatic take-off to 3 m", abs(h.state.t_d + 3) < 0.5, f"height {-h.state.t_d:.2f} m")

        # camera mount on output 5
        pwm = {}
        for deg in (-70, -10, 0, 50):
            h.mount_pitch(deg)
            h.run(2.0, on_step=lambda hh, s: hh.send_velocity_yaw(0, 0, 0, yaw_rate=0.0))
            pwm[deg] = h.servo5
        want = {deg: round(1500 + (deg + 10) * US_PER_DEG) for deg in pwm}
        rep.add("cradle servo follows pitch targets, 1500 us is 10 deg down", all(abs(pwm[d] - want[d]) <= 15 for d in pwm),
                f"degrees: pulse {pwm} us (want {want})")

        # velocity control + mount stabilisation while leaning
        h.mount_pitch(0)
        n0 = h.state.t_n
        lean = []
        h.run(6.0, on_step=lambda hh, s: (hh.send_velocity_yaw(spd, 0, 0, yaw=0.0), lean.append((s.t_pitch, hh.servo5)))[0])
        moved = h.state.t_n - n0
        rep.add("follows velocity commands", moved > 0.3 * spd * 6.0 and h.state.mode == GUIDED,
                f"moved {moved:.1f} m north in 6 s at {spd:g} m/s commanded")
        # largest nose-down pitch during the acceleration: servo must tilt the camera up by the same angle
        p_min, s_at = min(lean)
        want = 1500 + (10 - math.degrees(p_min)) * US_PER_DEG         # nose-down pitch is negative
        rep.add("cradle compensates the lean", abs(s_at - want) <= 60 and math.degrees(p_min) < -3,
                f"at pitch {math.degrees(p_min):.1f} deg pulse {s_at} us (want {want:.0f})")

        # app stalls: heartbeats continue, setpoints stop
        t0 = h.state.t
        v_at = {}
        h.run(4.0, on_step=lambda hh, s: v_at.setdefault(round(s.t - t0, 1), hh.speed()))
        v3 = h.speed()
        rep.add("stops when velocity commands stop (GUID_TIMEOUT)", v3 < 0.3 and h.state.mode == GUIDED,
                f"speed {v_at.get(1.0, float('nan')):.2f} m/s after 1 s, {v3:.2f} m/s after 4 s, mode {h.state.mode}")

        # phone dies: no heartbeats, no setpoints
        away = h.dist_home()
        h.heartbeat = False
        t0 = h.state.t
        left = h.run(12.0, until=lambda s: s.mode != GUIDED)
        t_fs = h.state.t - t0
        rep.add("lost phone link -> SmartRTL", left and h.state.mode == SMART_RTL and t_fs < 6.0,
                f"mode {h.state.mode} after {t_fs:.1f} s without heartbeat, {away:.1f} m from home")
        landed = h.run(180.0, until=lambda s: not s.armed)
        rep.add("retraces, lands and disarms by itself", landed and h.dist_home() < 2.0,
                f"disarmed {h.dist_home():.2f} m from the take-off point, {h.state.t - t0:.0f} s after link loss")


def fly_battery_and_land(drone: str, params: dict, rep: Report) -> None:
    spd = SHOT_SPEED
    with Flight(drone, name="battery", overrides=params, speedup=10) as h:
        h.wait_ready()
        h.arm()
        h.takeoff(5)
        h.run(8.0, on_step=lambda hh, s: hh.send_velocity_yaw(spd, 0, 0, yaw=0.0))
        hold = lambda hh, s: hh.send_velocity_yaw(0, 0, 0, yaw_rate=0.0)  # noqa: E731
        h.set_param("BATT_LOW_VOLT", 40.0)          # pretend the pack is low
        t0 = h.state.t
        hit = h.run(25.0, on_step=hold, until=lambda s: s.mode != GUIDED)
        rep.add("low battery -> SmartRTL", hit and h.state.mode == SMART_RTL,
                f"mode {h.state.mode} {h.state.t - t0:.0f} s after the voltage went low (BATT_LOW_TIMER 10 s)")
        h.set_param("BATT_CRT_VOLT", 39.0)
        t0 = h.state.t
        hit = h.run(25.0, until=lambda s: s.mode == LAND)
        rep.add("critical battery -> land now", hit, f"mode {h.state.mode} after {h.state.t - t0:.0f} s")
        landed = h.run(120.0, until=lambda s: not s.armed)
        rep.add("lands and disarms without a pilot", landed, f"armed={h.state.armed}, height {-h.state.t_d:.2f} m")


def fly_fence(drone: str, params: dict, rep: Report) -> None:
    spd = SHOT_SPEED
    up, radius, ceiling = (params[n] for n in ("WP_SPD_UP", "FENCE_RADIUS", "FENCE_ALT_MAX"))
    with Flight(drone, name="fence", overrides=params, speedup=15) as h:
        h.wait_ready()
        h.arm()
        h.takeoff(5)
        far = [0.0]

        def out(hh, s):
            hh.send_velocity_yaw(spd, 0, 0, yaw=0.0)
            far[0] = max(far[0], hh.dist_home())
            return s.mode == GUIDED
        h.run(radius / spd + 15.0, on_step=out)
        rep.add("stops inside the distance fence", far[0] < radius and h.state.mode == GUIDED,
                f"farthest {far[0]:.1f} m, fence {radius:g} m, mode {h.state.mode}")
        top = [0.0]

        def climb(hh, s):
            hh.send_velocity_yaw(0, 0, -up, yaw=0.0)
            top[0] = max(top[0], -s.t_d)
            return s.mode == GUIDED
        h.run(ceiling / up + 20.0, on_step=climb)
        rep.add("stops below the height fence", ceiling - 10 < top[0] < ceiling and h.state.mode == GUIDED,
                f"highest {top[0]:.1f} m, fence {ceiling:g} m, mode {h.state.mode}")
        h.set_mode(LAND)
        landed = h.run(240.0, until=lambda s: not s.armed)
        rep.add("LAND command lands and disarms", landed, f"armed={h.state.armed}")


BASIC = (fly_basic, fly_battery_and_land, fly_fence)


def fly(drone: str, function: str) -> tuple[list, float]:
    """One group of checks in its own process. A flight that never got going is tried once more."""
    import failsafe_checks
    fn = next(f for f in (*BASIC, *failsafe_checks.flights(drone), *failsafe_checks.BY_HAND) if f.__name__ == function)
    params, _ = param_set(drone[-1])
    start = time.time()
    for attempt in (1, 2):
        rep = Report(drone)
        try:
            fn(drone, params, rep)
            break
        except SitlError as err:
            rep.add(function, False, f"simulation error in try {attempt}: {err}")
    return rep.rows, time.time() - start


def main() -> int:
    import failsafe_checks
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("drones", nargs="*", default=["dragon_s", "dragon_l"])
    ap.add_argument("--only", default="", help="fly only the functions whose name contains this text")
    ap.add_argument("--by-hand", action="store_true", help="fly only the timing-sensitive checks (needs a quiet machine)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) * 3 // 4), help="simulators at the same time")
    args = ap.parse_args()
    drones, begin = args.drones or ["dragon_s", "dragon_l"], time.time()
    results = {d: {"checks": [], "not_exercised": param_set(d[-1])[1]} for d in drones}
    with ProcessPoolExecutor(args.jobs) as pool:
        waiting = [(d, f.__name__, pool.submit(fly, d, f.__name__)) for d in drones
                   for f in (failsafe_checks.BY_HAND if args.by_hand else (*BASIC, *failsafe_checks.flights(d)))
                   if args.only in f.__name__]
        for drone, name, job in waiting:
            rows, seconds = job.result()
            results[drone]["checks"] += rows
            print(f"{drone} {name} ({seconds:.0f} s)", flush=True)
            for r in rows:
                print(f"  [{'PASS' if r['pass'] else 'FAIL'}] {r['check']}: {r['detail']}", flush=True)
    failed = sum(not r["pass"] for d in results.values() for r in d["checks"])
    total = sum(len(d["checks"]) for d in results.values())
    if not args.only and not args.by_hand:
        out = os.path.join(HERE, "results.json")
        with open(out, "w") as f:
            json.dump({"when": time.strftime("%Y-%m-%d"), "results": results}, f, indent=1)
        print(f"details in {out}")
    print(f"{total - failed}/{total} checks passed in {(time.time() - begin) / 60:.0f} min")
    return 1 if failed or not total else 0


if __name__ == "__main__":
    sys.exit(main())
