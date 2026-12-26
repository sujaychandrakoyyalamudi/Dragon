#!/usr/bin/env python3
"""Fly the Dragon parameter files in ArduCopter SITL and check what they promise.

    cd ardupilot/tests && /home/user/venvs/sim/bin/python test_config_sitl.py [dragon_s] [dragon_l]

Uses the wind-test rig's harness (sim/harness.py) with the real parameter
files from ardupilot/params applied on top of the vehicle model. There is NO
remote control in these flights: the simulated receiver is switched off.

Hardware-only settings cannot be exercised in the simulator; they are listed
in the report as "not exercised" and replaced by the simulator's stand-ins
(simulated flow sensor and rangefinder instead of the MSP ones).
"""
from __future__ import annotations

import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim"))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))

from harness import GUIDED, Harness, SitlError, ml  # noqa: E402
from load_params import wanted  # noqa: E402

LAND, RTL, SMART_RTL, BRAKE = 9, 6, 21, 17
NOT_IN_SIM = ("FRAME_", "MOT_PWM_TYPE", "SERVO_BLH_", "SERVO_DSHOT_ESC", "BRD_", "NTF_", "SERIAL", "BATT_MONITOR",
              "BATT_AMP_PERVLT", "FLOW_TYPE", "RNGFND1_TYPE")
STAND_INS = {"FLOW_TYPE": 10, "SIM_FLOW_ENABLE": 1, "RNGFND1_TYPE": 100, "SIM_RC_FAIL": 1}


def param_set(drone: str) -> tuple[dict, list]:
    values = wanted(drone, "liion")
    skipped = sorted(k for k in values if k.startswith(NOT_IN_SIM))
    # the rig uses the rate controllers' error filter to emulate motor lag, which SITL lacks: leave it alone
    flown = {k: v for k, v in values.items() if k not in skipped and not k.endswith("_FLTE")}
    flown.update(STAND_INS)
    return flown, skipped


class Flight(Harness):
    """Harness plus what the Dragon Link board and the phone would add."""

    def __init__(self, *a, **k):
        self.servo5 = 0
        self.obstacle = None            # body-frame (x, y, z) of one obstacle point, or None for "nothing in range"
        self._last_prx = -math.inf
        self._prx = None                # MAVLink encoder with the Dragon Link board's identity
        self.modes: list[tuple[float, int]] = []
        super().__init__(*a, **k)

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
        if t - self._last_prx >= 0.099:             # the ring reports at 10 Hz, also when it sees nothing
            self._last_prx = t
            x, y, z = self.obstacle or (20.0, 0.0, 0.0)     # 20 m is beyond max_distance: keeps the sensor "alive"
            if self._prx is None:                   # same system as the vehicle, component 196: never the phone's id
                self._prx = ml.MAVLink(self, srcSystem=1, srcComponent=ml.MAV_COMP_ID_OBSTACLE_AVOIDANCE)
            self._prx.obstacle_distance_3d_send(int(t * 1000), ml.MAV_DISTANCE_SENSOR_LASER, ml.MAV_FRAME_BODY_FRD,
                                                65535, x, y, z, 0.2, 4.0)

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
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def fly_basic(drone: str, params: dict, rep: Report, spd: float) -> None:
    """No-remote arming, velocity control, stalled app, dead phone link."""
    with Flight(drone, overrides=params, speedup=10) as h:
        h.wait_ready()
        rc_fail = h.get_param("SIM_RC_FAIL")
        h.arm()
        rep.add("arms in GUIDED over MAVLink with no receiver", h.state.armed, f"SIM_RC_FAIL={rc_fail:g}, armed={h.state.armed}")
        h.takeoff(3)
        rep.add("automatic take-off to 3 m", abs(h.state.t_d + 3) < 0.5, f"height {-h.state.t_d:.2f} m")

        # camera mount on output 5
        pwm = {}
        for deg in (-90, 0, 30):
            h.mount_pitch(deg)
            h.run(2.0, on_step=lambda hh, s: hh.send_velocity_yaw(0, 0, 0, yaw_rate=0.0))
            pwm[deg] = h.servo5
        ok = abs(pwm[-90] - 900) <= 15 and abs(pwm[30] - 2100) <= 15 and abs(pwm[0] - 1800) <= 25
        rep.add("cradle servo follows pitch targets (-90/0/+30 deg)", ok, f"pulse {pwm[-90]}/{pwm[0]}/{pwm[30]} us (want 900/1800/2100)")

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
        want = 1800 - math.degrees(p_min) * 10.0          # 10 us per degree, nose-down pitch is negative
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


def fly_battery_and_land(drone: str, params: dict, rep: Report, spd: float) -> None:
    with Flight(drone, overrides=params, speedup=10) as h:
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


def fly_fence(drone: str, params: dict, rep: Report, spd: float, radius: float, up: float) -> None:
    with Flight(drone, overrides=params, speedup=20) as h:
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
        h.run(110.0 / up + 20.0, on_step=climb)
        rep.add("stops below the height fence", top[0] < 110.0 and h.state.mode == GUIDED,
                f"highest {top[0]:.1f} m, fence 110 m, mode {h.state.mode}")
        h.set_mode(LAND)
        landed = h.run(240.0, until=lambda s: not s.armed)
        rep.add("LAND command lands and disarms", landed, f"armed={h.state.armed}")


def fly_proximity(drone: str, params: dict, rep: Report, margin: float) -> None:
    """One obstacle point straight ahead, first seen at 3.5 m, as the ring would report it.

    This is the flight controller's own last-resort stop: the phone keeps flying into the obstacle at a constant speed.
    """
    for speed, least in ((2.0, margin - 0.3), (3.0, 0.5)):
        with Flight(drone, overrides=params, speedup=10) as h:
            h.wait_ready()
            h.arm()
            h.takeoff(4)
            wall_n = h.state.t_n + 6.0 + 4.0 * speed
            closest = [99.0]

            def step(hh, s):
                d = wall_n - s.t_n
                closest[0] = min(closest[0], d)
                if d <= 0.0:
                    return False                                         # contact
                hh.obstacle = (d, 0.0, 0.0) if 0.05 < d < 3.5 else None
                hh.send_velocity_yaw(speed, 0, 0, yaw=0.0)
                return s.mode == GUIDED
            h.run(20.0 + 5 * speed, on_step=step)
            rep.add(f"flight controller stops for an obstacle ahead, phone still commanding {speed:g} m/s",
                    closest[0] >= least and h.state.mode == GUIDED,
                    f"closest {closest[0]:.2f} m (need {least:.2f}; AVOID_MARGIN {margin:g} m)")


def main() -> int:
    drones = sys.argv[1:] or ["dragon_s", "dragon_l"]
    results = {}
    for drone in drones:
        short = drone[-1]
        params, skipped = param_set(short)
        rep = Report(drone)
        print(f"{drone}: {len(params)} settings flown, {len(skipped)} hardware-only settings not exercised", flush=True)
        spd = params["WP_SPD"]
        for fn, args in ((fly_basic, (min(spd, 4.0),)),
                         (fly_battery_and_land, (min(spd, 4.0),)),
                         (fly_fence, (spd, params["FENCE_RADIUS"], params["WP_SPD_UP"])),
                         (fly_proximity, (params["AVOID_MARGIN"],))):
            try:
                fn(drone, params, rep, *args)
            except SitlError as err:
                rep.add(fn.__name__, False, f"simulation error: {err}")
        results[drone] = {"checks": rep.rows, "not_exercised": skipped}
    out = os.path.join(HERE, "results.json")
    json.dump({"when": time.strftime("%Y-%m-%d"), "results": results}, open(out, "w"), indent=1)
    failed = sum(not r["pass"] for d in results.values() for r in d["checks"])
    total = sum(len(d["checks"]) for d in results.values())
    print(f"{total - failed}/{total} checks passed; details in {out}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
