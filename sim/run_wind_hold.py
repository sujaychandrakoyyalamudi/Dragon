#!/usr/bin/env python3
"""Position hold in wind: sweep wind speeds and find the strongest wind a vehicle can hold in.

For each wind speed and condition a fresh SITL instance takes off to 15 m, records its hover
point in still air, ramps the wind up and then has to stay on that point for a minute while
the companion keeps sending a zero-velocity GUIDED setpoint.

Conditions
    steady     constant wind
    turbulent  the same mean wind with Dryden turbulence (--turbulence, sigma/mean, default 0.18),
               flown with three different turbulence histories that must all be held
    gusts      the same mean wind plus five 1-cosine gusts of 1.5 to 6 s, three along the wind and
               two across it, each adding (gust - target)/target of the mean, from the vehicle file

Held means: no crash, failsafe or mode change, horizontal error at most 1.0 m RMS and 3.0 m peak,
height error at most 1.5 m. Errors use simulator truth, not the EKF.

    python run_wind_hold.py dragon_s dragon_l          # the sweeps given in the vehicle files
    python run_wind_hold.py dragon_l --winds 15 --conditions gusts --tag try
    python run_wind_hold.py dragon_l --plant cda 1.5 --plant mdrag 1.5 --tag drag150

Results go to results/<vehicle>/wind_hold[-tag].json, .csv and .png, the telemetry of every flight to runs/.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass

import numpy as np

import vehicle_model as vm
from harness import CSV_FIELDS, GUIDED, LOITER, Harness, SitlError

RESULTS = vm.SIM_DIR / "results"
CONDITIONS = ("steady", "turbulent", "gusts")
HOLD_RMS_M, HOLD_MAX_M, HOLD_ALT_M = 1.0, 3.0, 1.5
GUSTS = ((3, 1.5, 0), (15, 3.0, 0), (27, 6.0, 0), (39, 3.0, 90), (51, 1.5, 90))  # start, length [s], off the mean wind [deg]
ALTITUDE = 15.0


@dataclass(frozen=True)
class Case:
    vehicle: str
    wind: float
    condition: str
    seconds: float = 60.0
    turbulence: float = 0.18
    mode: str = "guided"
    seed: int = 1
    soc: float = 1.0
    wind_from: float = 0.0      # the nose points north; a wind along a body axis is SITL's worst case, see README
    plant: tuple = ()           # ((Vehicle field, factor), ...): the airframe differs from the autopilot's spec
    motor_lag: bool = True
    literal_power: bool = False
    home_alt: float = 0.0
    speedup: float = 40.0
    tag: str = ""
    params: tuple = ()

    @property
    def run_dir(self):
        return vm.SIM_DIR / "runs" / f"hold-{self.vehicle}{'-' + self.tag if self.tag else ''}-{self.condition}-{self.wind:g}-{self.seed}"


def fly(case: Case) -> dict:
    """Fly one case and return its metrics."""
    v = vm.load_vehicle(case.vehicle)
    plant = vm.scaled(v, dict(case.plant))
    ref = [0.0, 0.0, -ALTITUDE]
    lost: list[str] = []

    def on_step(h: Harness, s) -> bool | None:
        if case.mode == "guided":
            h.send_velocity_yaw(0, 0, 0, yaw=0.0)
        if h.phase in ("ramp", "settle", "hold"):
            error = math.hypot(s.t_n - ref[0], s.t_e - ref[1])
            if not s.armed or s.mode != wanted_mode:
                lost.append(f"{'disarmed' if not s.armed else f'mode changed to {s.mode}'}: "
                            + "; ".join(text for t, text in h.events if t > s.t - 3)[:160])
            elif s.t_d - ref[2] > 5 or s.t_d > -2:
                lost.append("altitude lost")
            elif s.tilt_deg > 80:
                lost.append("flipped")
            elif error > 30:
                lost.append("blown away")
            return not lost
        return None

    wanted_mode = LOITER if case.mode == "loiter" else GUIDED
    with Harness(v, case.run_dir, speedup=case.speedup, seed=case.seed, turbulence_height_m=ALTITUDE,
                 home=(40.0, -100.0, case.home_alt, 0.0), overrides=dict(case.params), plant=plant,
                 motor_lag=case.motor_lag, literal_power=case.literal_power) as h:
        h.wait_ready()
        h.arm()
        h.phase = "takeoff"
        h.takeoff(ALTITUDE)
        if case.soc < 1:
            h.set_param("SIM_BATT_VOLTAGE", vm.sitl_rest_voltage(v, case.soc))
        if case.mode == "loiter":
            h.rc_override(ch1=1500, ch2=1500, ch3=1500, ch4=1500)
            h.run(1)
            h.set_mode(LOITER)
        h.phase = "still air"
        h.run(10, on_step)
        ref[:] = [float(np.mean(c[-80:])) for c in h.column("t_n", "t_e", "t_d", phase="still air")]
        h.phase = "ramp"
        start = h.state.t
        turbulence = case.turbulence if case.condition == "turbulent" else 0.0

        def ramp(h, s):         # 1 m/s per second
            h.set_wind(min(case.wind, s.t - start), case.wind_from, turbulence)
            return on_step(h, s)
        h.run(case.wind + 0.1, ramp)
        if not lost:
            h.phase = "settle"
            h.run(10, on_step)
        if not lost:
            h.phase = "hold"
            if case.condition == "gusts":
                for delay, length, off_axis in GUSTS:
                    h.add_gust(case.wind * (v.wind_gust / v.wind_target - 1), length, delay, case.wind_from + off_axis)
            h.run(case.seconds, on_step)
        phase, rows, events, angle_max = h.phase, h.rows, h.events, h.get_param("ATC_ANGLE_MAX")
    return {**{k: x for k, x in asdict(case).items() if k not in ("params", "plant", "speedup", "tag")},
            "plant": dict(case.plant), "params": dict(case.params), **metrics(plant, case, rows, phase, ref, lost, angle_max),
            "events": sorted({text for t, text in events if t > start and any(
                k in text for k in ("ailsafe", "rash", "EKF", "Thrust", "attery", "ence", "imbalance"))})}


def metrics(v: vm.Vehicle, case: Case, rows, phase, ref, lost, angle_max) -> dict:
    log = {k: np.array(c, dtype=float) for k, c in zip(CSV_FIELDS, zip(*(r for r in rows if r[1] == phase))) if k != "phase"}
    error = np.hypot(log["t_n"] - ref[0], log["t_e"] - ref[1])
    height = -(log["t_d"] - ref[2])
    tilt = np.degrees(np.arccos(np.cos(np.radians(log["t_roll_deg"])) * np.cos(np.radians(log["t_pitch_deg"]))))
    asked = np.degrees(np.arccos(np.cos(np.radians(log["nav_roll"])) * np.cos(np.radians(log["nav_pitch"]))))
    motors = np.stack([log[f"m{i}"] for i in range(1, 5)])
    thrust_share = ((1 - v.expo) * motors + v.expo * motors ** 2).mean(axis=0)     # of the full thrust at this voltage
    power, est = log["volts"] * log["amps"], estimated_power(v, log, case)
    energy_wh = v.usable_fraction * v.capacity_ah * v.v_nominal
    rms = float(np.sqrt(np.mean(error ** 2)))
    held = not lost and rms <= HOLD_RMS_M and error.max() <= HOLD_MAX_M and np.abs(height).max() <= HOLD_ALT_M
    lean_limited = float(np.mean(asked > angle_max - 0.5))
    saturated = float(np.mean(motors.max(axis=0) >= 0.98))
    limits = [name for name, share in (("lean angle limit", lean_limited), ("thrust reserve", float(np.mean(thrust_share > 0.7))),
                                       ("motor saturation", saturated)) if share > 0.05]
    return {
        "held": bool(held), "lost": lost[0] if lost else "", "phase_measured": phase,
        "limited_by": " + ".join(limits),
        "pos_error_rms_m": round(rms, 3), "pos_error_max_m": round(float(error.max()), 3),
        "height_error_max_m": round(float(np.abs(height).max()), 3), "height_loss_max_m": round(float(max(-height.min(), 0)), 3),
        "tilt_mean_deg": round(float(tilt.mean()), 2), "tilt_max_deg": round(float(tilt.max()), 2),
        "lean_limit_deg": angle_max, "lean_limited_share": round(lean_limited, 4),
        "motor_mean": round(float(motors.mean()), 3), "motor_max": round(float(motors.max()), 3),
        "motor_saturated_share": round(saturated, 4), "thrust_share_mean": round(float(thrust_share.mean()), 3),
        "yaw_error_max_deg": round(float(np.abs((log["t_yaw_deg"] + 180) % 360 - 180).max()), 2),
        "wind_mean_ms": round(math.hypot(log["wind_n"].mean(), log["wind_e"].mean()), 2),
        "wind_max_ms": round(float(np.sqrt(log["wind_n"] ** 2 + log["wind_e"] ** 2 + log["wind_d"] ** 2).max()), 2),
        "power_sitl_w": round(float(power.mean()), 1), "power_est_w": round(float(est.mean()), 1),
        "endurance_sitl_min": round(60 * energy_wh / float(power.mean()), 1),
        "endurance_est_min": round(60 * energy_wh / float(est.mean()), 1),
        "volts_min": round(float(log["volts"].min()), 2), "ekf_variance_max": round(float(log["ekf_variance"].max()), 3),
    }


def estimated_power(v: vm.Vehicle, log: dict, case: Case) -> np.ndarray:
    """Rotor-theory power along a flight, from true attitude, air speed and specific force."""
    r, p, y = (np.radians(log[k]) for k in ("t_roll_deg", "t_pitch_deg", "t_yaw_deg"))
    vn, ve, vd = (log[f"t_v{a}"] - log[f"wind_{a}"] for a in "ned")      # velocity through the air
    forward, right = vn * np.cos(y) + ve * np.sin(y), -vn * np.sin(y) + ve * np.cos(y)
    down = np.sin(p) * np.cos(r) * forward - np.sin(r) * right + np.cos(p) * np.cos(r) * vd
    inflow = -down
    across = np.sqrt(np.maximum(vn ** 2 + ve ** 2 + vd ** 2 - inflow ** 2, 0))
    frame = vm.SitlFrame(vm.frame_json(v))
    rho = vm.air_density(case.home_alt + ALTITUDE)
    drag = 0.5 * rho * frame.area_cd * inflow * np.abs(inflow)
    k = v.mdrag * math.sqrt(rho * v.disc_area)
    thrust = -log["t_az"] * v.mass + drag
    force = thrust
    for _ in range(20):         # undo the drag SITL adds along the thrust axis
        thrust = force + k * inflow * np.sqrt(np.maximum(thrust, 0))
    return vm.estimate_power(v, thrust, inflow, across, rho)


def try_fly(case: Case) -> dict:
    try:
        return fly(case)
    except SitlError as err:
        raise SitlError(f"{case}: {err}") from None


def sweep(vehicle: str, conditions, winds, extend: bool, seeds: int, pool, **case_args) -> tuple[list[dict], dict]:
    """Fly all cases; with extend, go on past the last speed until something fails, then refine to 1 m/s.

    The turbulent condition is flown with several seeds and counts as held only if every one is.
    """
    results: dict[tuple[str, float, int], dict] = {}

    def fly_all(points):
        cases = [Case(vehicle, w, c, seed=n + 1, **case_args) for c, w in points
                 for n in range(seeds if c == "turbulent" else 1) if (c, w, n + 1) not in results]
        for res in pool.map(try_fly, cases):
            results[res["condition"], res["wind"], res["seed"]] = res
            print(f"  {vehicle} {res['condition']:9} {res['wind']:4.0f} m/s  {'held' if res['held'] else 'NOT HELD':8}  "
                  f"error rms {res['pos_error_rms_m']:6.2f} max {res['pos_error_max_m']:6.2f} m  tilt {res['tilt_mean_deg']:4.1f}/"
                  f"{res['tilt_max_deg']:4.1f} deg  motor {res['motor_mean']:.2f}/{res['motor_max']:.2f}  {res['limited_by']} {res['lost']}", flush=True)

    def limit(condition):
        """(last speed held without a failure below it, first speed not held or None)"""
        last = None
        for w in sorted({w for c, w, _ in results if c == condition}):
            if not all(r["held"] for (c, x, _), r in results.items() if (c, x) == (condition, w)):
                return last, w
            last = w
        return last, None

    fly_all([(c, w) for c in conditions for w in winds])
    if extend:
        cap = 2 * max(winds)
        while todo := [(c, limit(c)[0] + 2) for c in conditions if limit(c)[1] is None and limit(c)[0] + 2 <= cap]:
            fly_all(todo)
        fly_all([(c, lo + 1) for c in conditions for lo, hi in [limit(c)] if lo is not None and hi is not None and hi - lo > 1])
    rows = [results[k] for k in sorted(results, key=lambda k: (conditions.index(k[0]), k[1], k[2]))]
    summary = {}
    for c in conditions:
        held, failed = limit(c)
        bad = next((r for r in rows if r["condition"] == c and r["wind"] == failed and not r["held"]), {})
        summary[c] = {"max_wind_held_ms": held, "first_wind_not_held_ms": failed,
                      "what_failed": " / ".join(x for x in (bad.get("limited_by"), bad.get("lost")) if x)
                      or ("position error" if bad else "")}
    return rows, summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicles", nargs="+", help="names of files in vehicles/")
    ap.add_argument("--winds", type=float, nargs="+", help="mean wind speeds [m/s]; default: the target wind and 0 to sweep_max_ms in "
                    "steps of 2, then onwards until each condition fails")
    ap.add_argument("--conditions", nargs="+", choices=CONDITIONS, default=list(CONDITIONS))
    ap.add_argument("--seconds", type=float, default=60, help="length of the measured hold")
    ap.add_argument("--turbulence", type=float, default=0.18, help="sigma / mean wind for the turbulent condition")
    ap.add_argument("--mode", choices=("guided", "loiter"), default="guided")
    ap.add_argument("--seeds", type=int, default=3, help="number of different turbulence histories per wind speed")
    ap.add_argument("--soc", type=float, default=1.0, help="battery state of charge when the test starts, 0..1")
    ap.add_argument("--wind-from", type=float, default=0.0, help="wind direction [deg]; the nose points to 0")
    ap.add_argument("--plant", nargs=2, action="append", default=[], metavar=("FIELD", "FACTOR"),
                    help="multiply a vehicle_model.Vehicle value (cda, mdrag, max_thrust, inertia, motor_tau, ...) in the simulated "
                    "airframe only, not in the autopilot's set-up")
    ap.add_argument("--home-alt", type=float, default=0.0, help="field elevation [m AMSL]; thins the air")
    ap.add_argument("--no-motor-lag", action="store_true", help="use SITL's instant motors")
    ap.add_argument("--literal-power", action="store_true", help="feed electrical power into SITL's rotor model (README)")
    ap.add_argument("--param", nargs=2, action="append", default=[], metavar=("NAME", "VALUE"), help="ArduPilot parameter override")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--speedup", type=float, default=40)
    ap.add_argument("--tag", default="", help="suffix for the result files, for anything but the baseline")
    args = ap.parse_args()
    if args.winds and not args.tag:
        ap.error("--winds needs a --tag, otherwise it would replace the full sweep's results")
    import plot_results         # imports this module, hence not at the top
    with ProcessPoolExecutor(args.jobs) as pool:
        for name in args.vehicles:
            v = vm.load_vehicle(name)
            winds = args.winds or sorted({float(w) for w in np.arange(0, v.wind_sweep_max + 0.1, 2)} | {v.wind_target})
            rows, summary = sweep(
                name, args.conditions, winds, not args.winds, args.seeds, pool, seconds=args.seconds,
                turbulence=args.turbulence, mode=args.mode, soc=args.soc, wind_from=args.wind_from, home_alt=args.home_alt,
                plant=tuple((k, float(x)) for k, x in args.plant),
                motor_lag=not args.no_motor_lag, literal_power=args.literal_power, speedup=args.speedup, tag=args.tag,
                params=tuple((k, float(x)) for k, x in args.param))
            out = RESULTS / name
            out.mkdir(parents=True, exist_ok=True)
            stem = f"wind_hold{'-' + args.tag if args.tag else ''}"
            (out / f"{stem}.json").write_text(json.dumps(
                {"vehicle": name, "criteria": {"rms_m": HOLD_RMS_M, "max_m": HOLD_MAX_M, "height_m": HOLD_ALT_M},
                 "summary": summary, "runs": rows}, indent=1) + "\n")
            flat = [{k: x for k, x in r.items() if k not in ("params", "plant", "events")} for r in rows]
            with open(out / f"{stem}.csv", "w", newline="") as f:
                w = csv.DictWriter(f, flat[0])
                w.writeheader()
                w.writerows(flat)
            if len({r["wind"] for r in rows}) > 1:
                plot_results.wind_hold(name, args.tag)
            if not args.tag:
                plot_results.gust_response(name)
            print(f"{v.title}:")
            for c, s in summary.items():
                held, failed = s["max_wind_held_ms"], s["first_wind_not_held_ms"]
                print(f"  {c:9} " + ("not held at any speed flown" if held is None else f"holds up to {held:g} m/s")
                      + ("" if failed is None else f"; {failed:g} m/s fails: {s['what_failed']}"))


if __name__ == "__main__":
    main()
