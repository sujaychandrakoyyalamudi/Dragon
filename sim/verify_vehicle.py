#!/usr/bin/env python3
"""Fly each simulated vehicle and check that it reproduces its spec file.

Measured in flight and compared with the YAML spec:
    hover        thrust fraction, current, electrical power
    full thrust  static thrust, loaded pack voltage, vertical top speed
    steady wind  tilt angle and motor command against wind speed
    roll steps   the roll-rate loop, identified from the onboard log: angular acceleration per unit of
                 control output (thrust, arm and inertia together), motor lag, loop delay and resonance,
                 with the computed gains and with ArduCopter's default gains
    safety       flying into the ceiling and the radius of the fence, losing the link to the phone

Writes results/<vehicle>/verify.json and prints a table.

    python verify_vehicle.py [dragon_s dragon_l]
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st

import numpy as np

from pymavlink import DFReader

import vehicle_model as vm
from harness import GUIDED, RTL, Harness, ml

RESULTS = vm.SIM_DIR / "results"
ARDUCOPTER_DEFAULTS = {**{f"ATC_RAT_{ax}_{k}": x for ax in ("RLL", "PIT") for k, x in (
    ("P", 0.135), ("I", 0.135), ("D", 0.0036), ("FLTT", 20), ("FLTD", 20))}, "INS_GYRO_FILTER": 20}


def hold(h, _state):
    h.send_velocity_yaw(0, 0, 0, yaw=0.0)


def fly_wind_staircase(name: str) -> tuple[dict, list[dict]]:
    """Hover, then steady headwind in steps; returns hover figures and one row per wind speed."""
    with Harness(name, speedup=30, run_dir=vm.SIM_DIR / f"runs/verify-{name}-wind",
                 overrides={"BATT_FS_LOW_ACT": 0, "BATT_FS_CRT_ACT": 0}) as h:
        v = h.vehicle
        frame = vm.SitlFrame(vm.frame_json(v))
        h.wait_ready()
        h.arm()
        h.takeoff(15)
        rows = []
        for wind in np.linspace(0, v.wind_sweep_max, 8):
            wind = float(wind)
            h.set_wind(wind, 0)
            h.phase = "settle"
            h.run(12, hold)
            h.phase = f"{wind:.2f}"
            h.run(10, hold)
            log = [dict(zip(("roll", "pitch", "volts", "amps", "m1", "m2", "m3", "m4"), r)) for r in zip(
                *h.column("t_roll_deg", "t_pitch_deg", "volts", "amps", "m1", "m2", "m3", "m4", phase=h.phase))]
            command = st.mean((r["m1"] + r["m2"] + r["m3"] + r["m4"]) / 4 for r in log)
            volts, amps = st.mean(r["volts"] for r in log), st.mean(r["amps"] for r in log)
            rows.append({
                "wind_ms": round(wind, 2),
                "tilt_deg": round(st.mean(math.hypot(r["roll"], r["pitch"]) for r in log), 2),
                "tilt_spec_deg": round(vm.spec_trim(v, wind)["tilt_deg"], 2),
                "tilt_sitl_equations_deg": round(frame.trim(wind)["tilt_deg"], 2),
                "motor_command": round(command, 3),
                "thrust_fraction": round(((1 - v.expo) * command + v.expo * command ** 2) * (volts / v.v_full) ** 2, 4),
                "volts": round(volts, 2), "amps": round(amps, 2), "power_w": round(volts * amps, 1)})
        hover = {
            "thrust_fraction": {"spec": round(v.hover_thrust_fraction, 4), "sim": rows[0]["thrust_fraction"]},
            "MOT_THST_HOVER": {"spec": round(v.hover_thrust_fraction, 4), "sim": round(h.get_param("MOT_THST_HOVER"), 4)},
            "power_w": {"spec": v.hover_power, "sim": rows[0]["power_w"]},
            "current_a": {"spec": round(v.hover_power / rows[0]["volts"], 2), "sim": rows[0]["amps"],
                          "note": f"spec power at the {rows[0]['volts']} V measured in the hover"},
        }
        return hover, rows


def fly_full_thrust(name: str) -> dict:
    """Full collective, level: static thrust from the first tenths of a second, then the vertical top speed."""
    with Harness(name, speedup=5, step_hz=100, telemetry_hz=200, run_dir=vm.SIM_DIR / f"runs/verify-{name}-thrust",
                 overrides={"GUID_OPTIONS": 8, "FENCE_ENABLE": 0, "SIM_GYR1_RND": 0, "SIM_GYR2_RND": 0}) as h:
        v = h.vehicle
        frame = vm.SitlFrame(vm.frame_json(v))
        h.command(ml.MAV_CMD_SET_MESSAGE_INTERVAL, ml.MAVLINK_MSG_ID_BATTERY_STATUS, 20000)
        h.wait_ready()
        h.arm()
        h.takeoff(10)
        h.run(5, hold)
        h.phase = "full"
        h.run(5, lambda h, s: h.send_attitude_thrust(0, 0, 0, 1.0))

        # Thrust before inflow loss and drag, reconstructed with the drag terms SITL applies
        q = 0.5 * frame.rho_ref * frame.area_cd
        k = v.mdrag * math.sqrt(frame.rho_ref * v.disc_area)
        t, az, vd, volts, amps, m1 = (np.array(c) for c in h.column("t", "t_az", "t_vd", "volts", "amps", "m1", phase="full"))
        force = -az * v.mass
        inflow = force + q * vd ** 2
        for _ in range(20):
            inflow = force + q * vd ** 2 + k * np.abs(vd) * np.sqrt(np.maximum(inflow, 0))
        static = inflow + 0.5 * frame.rho_ref * frame.effective_area * vd ** 2
        window = (t > t[0] + 0.4) & (t < t[0] + 1.0) & (m1 > 0.985)
        load_v = float(np.mean(volts[window]))
        expected = v.max_thrust * (load_v / v.max_thrust_v) ** 2
        return {
            "peak_force_kgf": round(float(np.max(force)) / vm.G, 3),
            "loaded_voltage_v": round(load_v, 2),
            "current_a": round(float(np.mean(amps[window])), 1),
            "static_thrust_kgf": {"spec_at_this_voltage": round(expected / vm.G, 3),
                                  "sim": round(float(np.mean(static[window])) / vm.G, 3)},
            "static_thrust_full_voltage_kgf": {
                "spec": round(v.max_thrust / vm.G, 3),
                "sim": round(float(np.mean(static[window])) * (v.max_thrust_v / load_v) ** 2 / vm.G, 3)},
            "vertical_top_speed_ms": round(float(-np.min(vd)), 1),
        }


def _transfer(t, x, y) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Frequency [rad/s], response y/x and coherence, averaged over 2.56 s windows resampled to 400 Hz."""
    n, grid = 1024, np.arange(t[0], t[-1], 1 / 400)
    x, y, window = np.interp(grid, t, x), np.interp(grid, t, y), np.hanning(n)
    parts = [(np.fft.rfft(window * (x[i:i + n] - x[i:i + n].mean())), np.fft.rfft(window * (y[i:i + n] - y[i:i + n].mean())))
             for i in range(0, len(grid) - n, n // 4)]
    xx, yy = (sum(np.abs(p[i]) ** 2 for p in parts) for i in (0, 1))
    xy = sum(np.conj(a) * b for a, b in parts)
    return 2 * np.pi * np.fft.rfftfreq(n, 1 / 400), xy / xx, np.abs(xy) ** 2 / (xx * yy)


def fly_rate_loop(name: str, label: str, params: dict, pitch: bool = False) -> dict:
    """Roll (or pitch) to and fro at random intervals and identify that rate loop between 1 and 15 Hz."""
    run_dir = vm.SIM_DIR / f"runs/verify-{name}-rate-{label}"
    with Harness(name, speedup=5, step_hz=100, run_dir=run_dir, dataflash=True, overrides={
            **params, "LOG_BITMASK": 1 + 4096, "SIM_GYR1_RND": 0, "SIM_GYR2_RND": 0}) as h:    # attitude and PID at full rate
        h.wait_ready()
        h.arm()
        h.takeoff(20)
        h.run(3, hold)
        start, rng = h.state.t, np.random.default_rng(1)
        for k in range(60):
            lean = math.radians(6 if k % 2 else -6)
            h.run(rng.uniform(0.15, 0.6), lambda h, s: h.send_attitude_thrust(0 if pitch else lean, lean if pitch else 0, 0, 0.5))
            if k % 10 == 9:
                h.run(3, hold)
        end, gyro_hz, v = h.state.t, h.get_param("INS_GYRO_FILTER"), h.vehicle
    log, rows = DFReader.DFReader_binary(str(next((run_dir / "logs").glob("*.BIN"))), zero_time_base=True), []
    while (m := log.recv_match(type="PIDP" if pitch else "PIDR")) is not None:
        if start < m.TimeUS * 1e-6 < end:
            rows.append((m.TimeUS * 1e-6, m.Tar, m.Act, m.Err, m.P + m.I + m.D))
    t, target, actual, error, output = np.array(rows).T

    w, airframe, sure = _transfer(t, output, actual)
    use = (w > 2 * np.pi) & (w < 2 * np.pi * 15) & (sure > 0.9)
    s = 1j * w[use] / (2 * np.pi * gyro_hz)
    airframe = airframe[use] * 1j * w[use] * (1 + math.sqrt(2) * s + s ** 2)        # without 1/s and the gyro filter
    lag = _transfer(t, target - actual, error)[1][use]                              # the filter that stands in for motor lag
    closed = np.abs(_transfer(t, target, actual)[1])
    peak = max(np.where((w > 2 * np.pi) & (w < 2 * np.pi * 15))[0], key=lambda i: closed[i])
    return {
        "airframe_gain_rads2": {"spec": round(vm.rate_gains(v)["PIT" if pitch else "RLL"]["gain"]),
                                "sim": round(float(np.median(np.abs(airframe))))},
        "motor_lag_ms": {"spec": 1000 * v.motor_tau, "sim": round(1000 * float(np.median(np.sqrt(np.abs(lag) ** -2 - 1) / w[use])), 1)},
        "loop_delay_ms": round(-1000 * float(np.polyfit(w[use], np.unwrap(np.angle(airframe)), 1)[0]), 1),
        "closed_loop_peak": round(float(closed[peak]), 2), "closed_loop_peak_hz": round(float(w[peak] / 2 / np.pi), 1),
    }


def fly_safety(name: str) -> dict:
    """Try to leave the fence, then lose the link: how far does it get, what does it do?"""
    with Harness(name, speedup=30, run_dir=vm.SIM_DIR / f"runs/verify-{name}-safety", overrides={"BATT_FS_LOW_ACT": 0}) as h:
        speed = h.vehicle.max_speed
        h.wait_ready()
        h.arm()
        h.takeoff(100)
        h.run(15, lambda h, s: h.send_velocity_yaw(0, 0, -3, yaw=0))
        h.run(150 / speed + 15, lambda h, s: h.send_velocity_yaw(speed, 0, 0, yaw=0))
        height, distance, mode, lost = -min(h.column("t_d")), max(h.column("t_n")), h.state.mode, h.state.t
        h.heartbeat = False
        h.run(20, until=lambda s: s.mode == RTL)
        delay = h.state.t - lost
        h.run(200, until=lambda s: not s.armed)
        return {"ceiling_reached_m": round(height, 1), "radius_reached_m": round(distance, 1),
                "still_guided_at_fence": mode == GUIDED, "rtl_after_link_loss_s": round(delay, 1),
                "landed_from_home_m": round(math.hypot(h.state.t_n, h.state.t_e), 1), "disarmed": not h.state.armed}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicles", nargs="*", default=["dragon_s", "dragon_l"])
    for name in ap.parse_args().vehicles:
        hover, wind = fly_wind_staircase(name)
        thrust = fly_full_thrust(name)
        loops = {"rate loop": fly_rate_loop(name, "computed", {}),
                 "default gains": fly_rate_loop(name, "default", ARDUCOPTER_DEFAULTS)}
        v = vm.load_vehicle(name)
        if abs(v.arm_x - v.arm_y) > 0.001:      # longer than wide: the pitch loop has its own arm
            loops["rate loop pitch"] = fly_rate_loop(name, "computed-pitch", {}, pitch=True)
        safety = fly_safety(name)
        out = RESULTS / name
        out.mkdir(parents=True, exist_ok=True)
        (out / "verify.json").write_text(json.dumps(
            {"hover": hover, "full_thrust": thrust, "steady_wind": wind, **{k.replace(" ", "_"): x for k, x in loops.items()},
             "safety": safety}, indent=2) + "\n")
        print(f"\n{name}\n{'':34}{'spec':>10}{'sim':>10}{'diff':>8}")
        for label, group in (("hover", hover), ("full thrust", thrust), *loops.items()):
            for key, val in group.items():
                if isinstance(val, dict):
                    a, b = [x for k, x in val.items() if k in ("spec", "spec_at_this_voltage")][0], val["sim"]
                    print(f"  {label + ' ' + key:32}{a:10.4g}{b:10.4g}{100 * (b / a - 1):7.1f}%")
                else:
                    print(f"  {label + ' ' + key:32}{'':10}{val:10.4g}")
        for r in wind:
            print(f"  wind {r['wind_ms']:5.1f} m/s: tilt spec {r['tilt_spec_deg']:5.1f}  SITL equations "
                  f"{r['tilt_sitl_equations_deg']:5.1f}  sim {r['tilt_deg']:5.1f} deg, motor {r['motor_command']:.2f}, "
                  f"SITL power {r['power_w']:.0f} W")
        print(f"  fence: stopped at {safety['ceiling_reached_m']} m height and {safety['radius_reached_m']} m distance; link lost: "
              f"RTL after {safety['rtl_after_link_loss_s']} s, landed {safety['landed_from_home_m']} m from home")


if __name__ == "__main__":
    main()
