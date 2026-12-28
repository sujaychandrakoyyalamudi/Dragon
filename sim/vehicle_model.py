#!/usr/bin/env python3
"""Convert a physical vehicle spec (YAML) into ArduPilot inputs.

    vehicles/<name>.yaml --> <name>.frame.json   SITL frame model
                         --> <name>.flight.parm  ArduCopter parameters, also a starting point for the real vehicle
                         --> <name>.sitl.parm    simulator-only overlay (calibration stand-ins, wind set-up, motor lag)

Nothing about a vehicle is hard-coded here: every number comes from the YAML file
or from a formula applied to it. README.md explains the physics mapping.

    python vehicle_model.py                 # regenerate vehicles/generated/ for all vehicles
    python vehicle_model.py dragon_s        # one vehicle, by name or by path
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import yaml

SIM_DIR = Path(__file__).resolve().parent
VEHICLE_DIR = SIM_DIR / "vehicles"
GENERATED_DIR = VEHICLE_DIR / "generated"

G = 9.80665
INCH = 0.0254
SPIN_MIN, SPIN_MAX = 0.15, 0.95     # MOT_SPIN_MIN / MOT_SPIN_MAX, ArduCopter defaults
PWM_MIN, PWM_MAX = 1000, 2000
SITL_AMP_PER_VOLT = 17.0            # scaling SITL applies to its fake current sensor
LOOP_DELAY_S = 1.5 / 400.0          # gyro sample to motor output, assumed for real hardware; SITL has less (verify_vehicle.py)


def air_density(alt_amsl_m: float) -> float:
    """1976 standard atmosphere, troposphere (the model SITL uses)."""
    return 1.225 * (1.0 - 0.0065 * alt_amsl_m / 288.15) ** 4.2559


def bisect(f, lo: float, hi: float, n: int = 80) -> float:
    flo = f(lo)
    if flo * f(hi) > 0:
        raise ValueError(f"no sign change between {lo} and {hi}")
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        if flo * f(mid) <= 0:
            hi = mid
        else:
            lo, flo = mid, f(mid)
    return 0.5 * (lo + hi)


# ----------------------------------------------------------------------- spec
@dataclass
class Vehicle:
    """Physical spec, SI units (angles in degrees)."""
    name: str
    title: str
    mass: float
    diagonal: float
    arm_x: float                # m, motor shafts ahead of and behind the centre
    arm_y: float                # m, motor shafts to each side of the centre line
    prop_in: float
    inertia: tuple[float, float, float]
    hover_power: float
    max_thrust: float           # N, all motors, static, max_thrust_v at the ESCs
    max_thrust_v: float
    chemistry: str
    cells: int
    capacity_ah: float
    resistance: float
    cell_full: float
    cell_nominal: float
    cell_empty: float
    usable_fraction: float
    cda: float
    mdrag: float
    mdrag_height: float
    motor_tau: float
    torque_ratio: float         # reaction torque / (thrust * prop diameter)
    drive_efficiency: float
    rate_crossover: float
    yaw_crossover: float
    angle_max: float
    max_speed: float
    wind_target: float
    wind_gust: float
    wind_sweep_max: float
    motors: int = 4
    source: str = ""

    @property
    def weight(self) -> float:
        return self.mass * G

    @property
    def prop_d(self) -> float:
        return self.prop_in * INCH

    @property
    def disc_area(self) -> float:
        return self.motors * math.pi / 4 * self.prop_d ** 2

    @property
    def v_full(self) -> float:
        return self.cells * self.cell_full

    @property
    def v_nominal(self) -> float:
        return self.cells * self.cell_nominal

    @property
    def max_thrust_full_v(self) -> float:
        """Static thrust with an ideal, sag-free full pack [N]. Thrust goes with voltage squared."""
        return self.max_thrust * (self.v_full / self.max_thrust_v) ** 2

    @property
    def ideal_hover_power(self) -> float:
        """Induced power of an ideal actuator disc at hover [W]."""
        return self.weight ** 1.5 / math.sqrt(2 * air_density(0) * self.disc_area)

    @property
    def power_ratio(self) -> float:
        """Ideal induced power / electrical power at hover (figure of merit x drive efficiency)."""
        return self.ideal_hover_power / self.hover_power

    @property
    def expo(self) -> float:
        """MOT_THST_EXPO from Mission Planner's initial-parameter formula."""
        return min(round(0.15686 * math.log(self.prop_in) + 0.23693, 2), 0.80)

    @property
    def hover_thrust_fraction(self) -> float:
        return self.weight / self.max_thrust_full_v


def load_vehicle(name_or_path: str | Path) -> Vehicle:
    path = Path(name_or_path)
    if not path.suffix:
        path = VEHICLE_DIR / f"{name_or_path}.yaml"
    d = yaml.safe_load(path.read_text())
    geo, pwr, bat, aero, mot, ctl, wind = (d[k] for k in (
        "geometry", "power", "battery", "aero", "motor", "control", "wind"))
    # A square X unless the frame says where its motors are (a frame that is longer than wide).
    square = 0.5 * float(geo["diagonal_m"]) * math.sin(math.radians(45))
    arm_x, arm_y = float(geo.get("motor_x_m", square)), float(geo.get("motor_y_m", square))
    if abs(2 * math.hypot(arm_x, arm_y) - float(geo["diagonal_m"])) > 0.002:
        raise ValueError(f"{path.name}: diagonal_m does not agree with motor_x_m and motor_y_m")
    v = Vehicle(
        name=d["name"], title=d["title"], mass=float(d["mass_kg"]),
        diagonal=float(geo["diagonal_m"]), arm_x=arm_x, arm_y=arm_y, prop_in=float(geo["prop_diameter_in"]),
        inertia=tuple(float(x) for x in d["inertia_kgm2"]),
        hover_power=float(pwr["hover_power_w"]),
        max_thrust=float(pwr["max_thrust_kgf"]) * G,
        max_thrust_v=float(pwr["max_thrust_voltage_v"]),
        chemistry=bat["chemistry"], cells=int(bat["cells"]),
        capacity_ah=float(bat["capacity_mah"]) / 1000, resistance=float(bat["resistance_ohm"]),
        cell_full=float(bat["cell_full_v"]), cell_nominal=float(bat["cell_nominal_v"]),
        cell_empty=float(bat["cell_empty_v"]), usable_fraction=float(bat["usable_fraction"]),
        cda=float(aero["cda_m2"]), mdrag=float(aero["momentum_drag_coef"]),
        mdrag_height=float(aero["momentum_drag_height_m"]),
        motor_tau=float(mot["time_constant_s"]), torque_ratio=float(mot["torque_per_thrust_d"]),
        drive_efficiency=float(mot["drive_efficiency"]),
        rate_crossover=float(ctl["rate_crossover_rads"]), yaw_crossover=float(ctl["yaw_crossover_rads"]),
        angle_max=float(ctl["angle_max_deg"]), max_speed=float(ctl["max_speed_ms"]),
        wind_target=float(wind["target_ms"]), wind_gust=float(wind["gust_ms"]),
        wind_sweep_max=float(wind["sweep_max_ms"]), source=str(path),
    )
    if not 0.2 < v.power_ratio < 0.9:
        raise ValueError(f"{path}: hover power {v.hover_power:.0f} W is implausible, "
                         f"an ideal rotor needs {v.ideal_hover_power:.0f} W")
    if v.hover_thrust_fraction > 0.75:     # the pack-limited variants go down to about 1.5
        raise ValueError(f"{path}: thrust-to-weight ratio below 1.33")
    return v


def scaled(v: Vehicle, factors: dict[str, float]) -> Vehicle:
    """The vehicle with some spec values multiplied, e.g. {"cda": 1.5}, to try out a wrong estimate."""
    def times(x, f):
        return tuple(i * f for i in x) if isinstance(x, tuple) else x * f
    return replace(v, **{k: times(getattr(v, k), f) for k, f in factors.items()})


# ------------------------------------------------- physics predicted from the spec
def spec_wind_at_tilt(v: Vehicle, tilt_deg: float, rho: float | None = None) -> float:
    """Steady wind [m/s] in which the spec's drag needs this much tilt."""
    rho = air_density(0) if rho is None else rho
    a = 0.5 * rho * v.cda
    b = v.mdrag * math.sqrt(rho * v.disc_area * v.weight / math.cos(math.radians(tilt_deg)))
    return (-b + math.sqrt(b * b + 4 * a * v.weight * math.tan(math.radians(tilt_deg)))) / (2 * a)


def spec_trim(v: Vehicle, wind: float, rho: float | None = None) -> dict:
    """Hover trim in steady wind from the spec alone: body drag along the wind, no lift or down-force."""
    rho = air_density(0) if rho is None else rho

    def residual(tilt):
        thrust = v.weight / math.cos(tilt)
        drag = 0.5 * rho * v.cda * wind ** 2 + v.mdrag * wind * math.sqrt(rho * v.disc_area * thrust)
        return math.tan(tilt) - drag / v.weight

    tilt = bisect(residual, 0.0, math.radians(85)) if wind > 0 else 0.0
    return {"tilt_deg": math.degrees(tilt), "thrust_n": v.weight / math.cos(tilt)}


def estimate_power(v: Vehicle, thrust, inflow, crossflow, rho: float | None = None):
    """Electrical power [W] from rotor theory, for thrust [N], air speed through [m/s] and across [m/s] the discs.

    SITL charges a fixed number of watts per newton, which hides the cost of flying in wind.
    This is Glauert momentum theory plus blade profile power, scaled so that hover needs the
    spec's hover power. Fixed-pitch props must spin faster when air is pushed through them, so
    profile power grows with rpm cubed. An estimate, good to perhaps 20-30%.
    """
    rho = air_density(0) if rho is None else rho
    thrust, inflow, crossflow = (np.asarray(x, dtype=float) for x in (thrust, inflow, crossflow))
    induced_factor, ct = 1.15, 0.11
    vh_hover_sq = v.weight / (2 * rho * v.disc_area)
    vh_sq = np.maximum(thrust, 0) / (2 * rho * v.disc_area)
    vi = np.sqrt(vh_sq)
    for _ in range(60):
        vi = 0.5 * vi + 0.5 * vh_sq / np.sqrt(crossflow ** 2 + (inflow + vi) ** 2 + 1e-9)
    profile_hover = v.drive_efficiency * v.hover_power - induced_factor * v.weight * math.sqrt(vh_hover_sq)
    if profile_hover < 0:
        raise ValueError(f"{v.name}: drive_efficiency {v.drive_efficiency} is too low for the stated hover power")
    rpm_ratio = np.sqrt(np.maximum(thrust, 0) / v.weight + np.maximum(inflow, 0) ** 2 / (4 * vh_hover_sq))
    tip_hover = math.pi * math.sqrt(v.weight / v.motors / (rho * ct * v.prop_d ** 2))
    mu = crossflow / np.maximum(tip_hover * rpm_ratio, 1.0)
    shaft = thrust * (induced_factor * vi + inflow) + profile_hover * rpm_ratio ** 3 * (1 + 4.65 * mu ** 2)
    return shaft / v.drive_efficiency


# --------------------------------------------- the equations SITL itself evaluates
class SitlFrame:
    """Static copy of ArduPilot 4.7 Frame::init, Motor::calc_thrust and Frame::calculate_forces.

    Used to choose the JSON values and to predict what the simulator must show if
    those values were loaded correctly.
    """

    def __init__(self, js: dict):
        self.js = js
        self.rho_ref = air_density(js["refAlt"])
        self.weight = js["mass"] * G
        a = math.radians(js["refAngle"])
        drag = self.weight * math.tan(a)
        mdrag = math.cos(a) * js["mdrag_coef"] * js["refSpd"] * math.cos(a) * math.sqrt(
            self.weight / math.cos(a) * self.rho_ref * js["disc_area"])
        if mdrag > drag:
            raise ValueError("momentum drag alone exceeds the reference drag; SITL would zero the body drag")
        self.area_cd = (drag - mdrag) / (0.5 * self.rho_ref * js["refSpd"] ** 2)
        hover_power = js["refCurrent"] * js["refVoltage"]
        v_out = 2 * hover_power / self.weight
        self.effective_area = self.weight / (0.5 * self.rho_ref * v_out ** 2)
        self.v_out_max = v_out / math.sqrt(js["hoverThrOut"])
        self.power_factor = hover_power / self.weight
        self.expo = js["propExpo"]

    def thrust(self, command, v_in=0.0, volt_scale=1.0, rho=None):
        """Total thrust [N] for a motor command 0..1 (all motors equal)."""
        rho = self.rho_ref if rho is None else rho
        v_out_sq = (volt_scale * self.v_out_max) ** 2 * ((1 - self.expo) * command + self.expo * command ** 2)
        return 0.5 * rho * self.effective_area * (v_out_sq - np.maximum(v_in, 0.0) ** 2)

    def trim(self, wind: float, rest_voltage: float | None = None, rho: float | None = None) -> dict:
        """Steady position hold in horizontal wind: tilt, thrust, motor command, current."""
        js, rho = self.js, self.rho_ref if rho is None else rho
        rest_voltage = js["maxVoltage"] if rest_voltage is None else rest_voltage
        q = 0.5 * rho * self.area_cd
        k = js["mdrag_coef"] * math.sqrt(rho * js["disc_area"])

        def solve_thrust(tilt):     # force balance along the thrust axis
            thrust, vz = self.weight, wind * math.sin(tilt)
            for _ in range(60):
                thrust = self.weight * math.cos(tilt) + q * vz ** 2 + k * vz * math.sqrt(thrust)
            return thrust

        def residual(tilt):         # force balance along the body x axis
            vx = wind * math.cos(tilt)
            return self.weight * math.sin(tilt) - q * vx ** 2 - k * vx * math.sqrt(solve_thrust(tilt))

        tilt = bisect(residual, 0.0, math.radians(85)) if wind > 0 else 0.0
        thrust = solve_thrust(tilt)
        power = self.power_factor * thrust
        volts = 0.5 * (rest_voltage + math.sqrt(max(rest_voltage ** 2 - 4 * js["refBatRes"] * power, 0.0)))
        v_in = wind * math.sin(tilt)
        full = self.thrust(1.0, v_in, volts / js["maxVoltage"], rho)
        command = 1.0
        if full > thrust:
            command = bisect(lambda c: float(self.thrust(c, v_in, volts / js["maxVoltage"], rho)) - thrust, 0.0, 1.0)
        return {"tilt_deg": math.degrees(tilt), "thrust_n": thrust, "command": command,
                "volts": volts, "sim_current_a": power / volts, "max_thrust_n": float(full)}


# Resting cell voltage against state of charge, from ArduPilot's SIM_Battery.cpp (upper part of the table)
_SITL_SOC = np.array([(1.5, 2.8), (2.0, 2.977), (3.85, 3.091), (7.69, 3.165), (11.54, 3.218), (15.38, 3.296), (19.23, 3.379),
                      (23.08, 3.462), (26.92, 3.503), (30.77, 3.543), (34.62, 3.588), (38.46, 3.636), (42.31, 3.679),
                      (46.15, 3.715), (50.0, 3.742), (53.85, 3.783), (57.69, 3.801), (61.54, 3.833), (65.38, 3.854),
                      (69.23, 3.887), (73.08, 3.908), (76.92, 3.943), (80.77, 3.987), (84.62, 4.039), (88.46, 4.071),
                      (92.31, 4.085), (96.15, 4.112), (100.0, 4.173)])


def sitl_rest_voltage(v: Vehicle, soc: float) -> float:
    """Pack voltage at rest that SITL associates with a state of charge 0..1 (SIM_BATT_VOLTAGE)."""
    return float(np.interp(100 * soc, _SITL_SOC[:, 0], _SITL_SOC[:, 1])) / _SITL_SOC[-1, 1] * v.v_full


def curve_inverse(fraction: float, expo: float) -> float:
    """Motor command 0..1 that gives a thrust fraction, inverse of (1-e)c + e c^2."""
    b = 1 - expo
    return (-b + math.sqrt(b * b + 4 * expo * fraction)) / (2 * expo)


# ------------------------------------------------------------------- frame JSON
def frame_json(v: Vehicle, literal_power: bool = False) -> dict:
    """SITL frame model for a spec.

    literal_power feeds the electrical hover power straight into refVoltage/refCurrent
    instead of the ideal induced power (sensitivity runs; README explains why it is not the default).
    """
    scale = 1.0 if literal_power else v.power_ratio
    ref_volts = v.v_nominal
    js = {
        "mass": v.mass,
        "diagonal_size": v.diagonal,
        "refSpd": 0.0,              # both solved below
        "refAngle": 0.0,
        "refVoltage": ref_volts,
        "refCurrent": scale * v.hover_power / ref_volts,
        "refAlt": 0.0,
        "maxVoltage": v.v_full,
        "battCapacityAh": scale * v.capacity_ah,
        "refBatRes": v.resistance / scale,
        "propExpo": v.expo,
        "refRotRate": 120.0,        # SITL default; only a very weak rotational damping
        "hoverThrOut": v.hover_thrust_fraction,
        "pwmMin": PWM_MIN,
        "pwmMax": PWM_MAX,
        "spin_min": SPIN_MIN,
        "spin_max": SPIN_MAX,
        "slew_max": 1.0 / (3 * v.motor_tau),
        "disc_area": v.disc_area,
        "mdrag_coef": v.mdrag,
        "moment_inertia": list(v.inertia),
        "num_motors": v.motors,
    }
    # ArduPilot quad-X order: front-right CCW, rear-left CCW, front-left CW, rear-right CW.
    # SITL's yaw torque is 0.05 * diagonal * command * thrust * factor.
    command = curve_inverse(v.hover_thrust_fraction, v.expo)
    yaw = v.torque_ratio * v.prop_d / (0.05 * v.diagonal * command)
    for i, (angle, sign) in enumerate(((45, 1), (-135, 1), (-45, -1), (135, -1)), start=1):
        a = math.radians(angle)
        js[f"motor{i}_position"] = [round(math.copysign(v.arm_x, math.cos(a)), 6),
                                    round(math.copysign(v.arm_y, math.sin(a)), 6), -v.mdrag_height]
        js[f"motor{i}_yaw"] = sign * yaw

    # SITL squares the body-axis velocity components separately, so its drag along the wind
    # falls with tilt. Match the spec at the lean limit: the maximum wind is then not
    # overstated, and at smaller angles the simulator has slightly more drag than the spec.
    js["refSpd"] = wind = spec_wind_at_tilt(v, v.angle_max)
    lowest = bisect(lambda a: _mdrag_margin(js, a), 0.01, 80.0) + 1e-6
    js["refAngle"] = bisect(
        lambda a: SitlFrame({**js, "refAngle": a}).trim(wind)["tilt_deg"] - v.angle_max, lowest, 80.0)
    return js


def _mdrag_margin(js: dict, angle_deg: float) -> float:
    a = math.radians(angle_deg)
    w = js["mass"] * G
    return w * math.tan(a) - math.cos(a) ** 2 * js["mdrag_coef"] * js["refSpd"] * math.sqrt(
        w / math.cos(a) * air_density(js["refAlt"]) * js["disc_area"])


# ------------------------------------------------------------------- parameters
def _round_to_100(x: float) -> float:
    return math.floor((x + 50) / 100) * 100


def gyro_filter_hz(prop_in: float) -> float:
    return max(20, round(289.22 * prop_in ** -0.838))


def loop_response(w, gain, p, i, d, fltd_hz, gyro_hz, lag_s):
    """Open-loop frequency response of a body-rate loop: PID, D filter, gyro filter, motor lag, delay, 1/s."""
    s = 1j * w
    wd, wg = 2 * math.pi * fltd_hz, 2 * math.pi * gyro_hz
    pid = p + i / s + d * s / (1 + s / wd)
    gyro = 1 / (1 + math.sqrt(2) * s / wg + (s / wg) ** 2)
    return gain * pid * gyro * np.exp(-s * LOOP_DELAY_S) / (1 + s * lag_s) / s


def loop_margins(gain, p, i, d, fltd_hz, gyro_hz, lag_s) -> dict:
    w = np.logspace(-1, 3.3, 20000)
    h = loop_response(w, gain, p, i, d, fltd_hz, gyro_hz, lag_s)
    mag, phase = np.abs(h), np.unwrap(np.angle(h))
    k = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0][-1]
    # phase starts near -180 deg because of the integrator pair; margins are read above it
    j = np.where((phase[:-1] > -math.pi) & (phase[1:] <= -math.pi) & (w[:-1] > w[k]))[0]
    return {"crossover_rads": float(w[k]), "phase_margin_deg": math.degrees(phase[k]) + 180,
            "gain_margin": float(1 / mag[j[0]]) if len(j) else math.inf}


def rate_gains(v: Vehicle) -> dict:
    """Roll/pitch/yaw rate gains that put each loop's crossover where the spec asks.

    ArduPilot's mixer gives +/-0.5 of a motor's full thrust per unit command, so the
    unit-command torque is 2 * T_motor_max * arm: the sideways arm for roll, the fore-and-aft arm for
    pitch. ArduPilot's X mixer does not know that a frame is longer than wide, so the gains carry it.
    """
    t_motor = v.max_thrust_full_v / v.motors
    gyro = gyro_filter_hz(v.prop_in)
    fltd = max(10.0, gyro / 2)
    out = {"gyro_hz": gyro, "fltd_hz": fltd}
    for axis, inertia, arm in (("RLL", v.inertia[0], v.arm_y), ("PIT", v.inertia[1], v.arm_x)):
        gain = 2 * t_motor * arm / inertia
        lead = 0.6 * v.motor_tau            # D/P, cancels part of the motor lag
        unit = abs(loop_response(np.array([v.rate_crossover]), gain, 1, 1, lead, fltd, gyro, v.motor_tau)[0])
        p = round(1 / unit, 4)
        out[axis] = {"P": p, "I": p, "D": round(p * lead, 5), "gain": gain}
        out[axis]["margins"] = loop_margins(gain, p, p, out[axis]["D"], fltd, gyro, v.motor_tau)
    gain = 2 * t_motor * v.torque_ratio * v.prop_d / v.inertia[2]
    p = round(v.yaw_crossover / gain, 3)
    out["YAW"] = {"P": p, "I": round(p / 10, 4), "D": 0.0, "gain": gain}
    return out


def flight_params(v: Vehicle) -> list[tuple[str, list[tuple[str, float]]]]:
    """ArduCopter 4.7 parameters: [(reason, [(name, value), ...]), ...]."""
    gains = rate_gains(v)
    prop, hover = v.prop_in, v.hover_thrust_fraction
    acc_rp = max(10000, _round_to_100(-2.613267 * prop ** 3 + 343.39216 * prop ** 2 - 15083.7121 * prop + 235771)) / 100
    acc_y = max(8000, _round_to_100(-900 * prop + 36000)) / 100
    fltd = gains["fltd_hz"]
    low, crit = (v.cell_empty + 0.3) * v.cells, (v.cell_empty + 0.2) * v.cells
    return [
        ("Quad X", [("FRAME_CLASS", 1), ("FRAME_TYPE", 1)]),
        ("Motors. Expo: Mission Planner formula for the prop size. Hover: weight / max thrust from the spec "
         "(MOT_HOVER_LEARN refines it in flight)",
         [("MOT_THST_EXPO", v.expo), ("MOT_THST_HOVER", round(hover, 4)), ("MOT_HOVER_LEARN", 2),
          ("MOT_SPIN_ARM", 0.10), ("MOT_SPIN_MIN", SPIN_MIN), ("MOT_SPIN_MAX", SPIN_MAX),
          ("MOT_BAT_VOLT_MAX", round(v.v_full, 2)), ("MOT_BAT_VOLT_MIN", round(v.cell_empty * v.cells, 2))]),
        ("Battery. Thresholds: Mission Planner formula for the chemistry. Low = RTL, critical = land. "
         "Thresholds act on the sag-compensated voltage",
         [("BATT_MONITOR", 4), ("BATT_CAPACITY", round(v.capacity_ah * 1000)),
          ("BATT_ARM_VOLT", round((v.cells - 1) * 0.1 + low, 2)),
          ("BATT_LOW_VOLT", round(low, 2)), ("BATT_CRT_VOLT", round(crit, 2)),
          ("BATT_FS_VOLTSRC", 1), ("BATT_FS_LOW_ACT", 2), ("BATT_FS_CRT_ACT", 1)]),
        ("Filters and angular acceleration limits: Mission Planner formulas for the prop size",
         [("INS_GYRO_FILTER", gains["gyro_hz"]), ("INS_ACCEL_FILTER", 10),
          ("ATC_ACC_R_MAX", acc_rp), ("ATC_ACC_P_MAX", acc_rp), ("ATC_ACC_Y_MAX", acc_y),
          ("ATC_RAT_RLL_FLTT", fltd), ("ATC_RAT_RLL_FLTD", fltd), ("ATC_RAT_RLL_FLTE", 0),
          ("ATC_RAT_PIT_FLTT", fltd), ("ATC_RAT_PIT_FLTD", fltd), ("ATC_RAT_PIT_FLTE", 0),
          ("ATC_RAT_YAW_FLTT", fltd), ("ATC_RAT_YAW_FLTE", 2), ("ATC_RAT_YAW_FLTD", 0)]),
        (f"Rate gains: crossover {v.rate_crossover:g} rad/s (roll, pitch) and {v.yaw_crossover:g} rad/s (yaw) for this "
         "thrust, arm and inertia. Starting values, run Autotune on the real vehicle",
         [(f"ATC_RAT_{ax}_{k}", gains[ax][k]) for ax in ("RLL", "PIT", "YAW") for k in "PID"]),
        ("Lean limit: the 30 deg default caps the wind that can be held",
         [("ATC_ANGLE_MAX", v.angle_max)]),
        ("Vertical acceleration loop: ArduPilot's rule, P = 0.1 x hover throttle, I = 0.2 x hover throttle",
         [("PSC_D_ACC_P", round(0.1 * hover, 4)), ("PSC_D_ACC_I", round(0.2 * hover, 4))]),
        ("Guided velocity control from the companion. GUID_OPTIONS 0 keeps the position loop closed around the "
         "integrated velocity setpoint, so zero velocity means hold this point; stop 1 s after the last setpoint",
         [("GUID_OPTIONS", 0), ("GUID_TIMEOUT", 1.0), ("WP_SPD", v.max_speed)]),
        ("Fence: 120 m ceiling (US limit is 400 ft = 122 m), 150 m radius, RTL on breach",
         [("FENCE_ENABLE", 1), ("FENCE_TYPE", 7), ("FENCE_ACTION", 3),
          ("FENCE_ALT_MAX", 120), ("FENCE_RADIUS", 150)]),
        ("Failsafes: RTL when the companion link is lost, land when the EKF fails",
         [("FS_GCS_ENABLE", 1), ("FS_EKF_ACTION", 1)]),
    ]


def sitl_params(v: Vehicle, motor_lag: bool = True, literal_power: bool = False,
                dataflash: bool = False) -> list[tuple[str, list[tuple[str, float]]]]:
    """Simulator-only parameters. Never load these on a real vehicle."""
    axes = "XYZ"
    out = [
        ("Stand-ins for sensor and radio calibration, so that the arming checks run normally",
         [(f"INS_ACC{n}OFFS_{a}", 0.001) for n in ("", "2") for a in axes]
         + [(f"INS_ACC{n}SCAL_{a}", 1.001) for n in ("", "2") for a in axes]
         + [(f"COMPASS_OFS{n}_{a}", o) for n in ("", "2", "3") for a, o in zip(axes, (5, 13, -18))]
         + [(f"RC{c}_{k}", x) for c in range(1, 9) for k, x in (("MIN", 1000), ("MAX", 2000), ("TRIM", 1500))]),
        ("Wind: same speed at every height (the default profile gives only 41% at 10 m) and "
         "a 16 ms filter so that scripted gusts arrive unchanged",
         [("SIM_WIND_T", 1), ("SIM_WIND_TC", 0.1)]),
        ("No terrain data; logs only when asked for",
         [("SIM_TERRAIN", 0), ("TERRAIN_ENABLE", 0), ("LOG_BACKEND_TYPE", 1 if dataflash else 0)]),
        ("Gyro noise with motors running [deg/s at full throttle]; the SITL default is noise-free",
         [("SIM_GYR1_RND", 10), ("SIM_GYR2_RND", 10)]),
    ]
    if not literal_power:
        out.append(("The frame model runs on ideal induced power; this restores the true current reading",
                    [("BATT_AMP_PERVLT", round(SITL_AMP_PER_VOLT / v.power_ratio, 4))]))
    if motor_lag:
        lag = v.motor_tau

        def hz(tau):
            return round(1 / (2 * math.pi * tau), 3)
        out.append((f"SITL motors respond instantly. A first-order error filter with the motor's {lag * 1000:.0f} ms "
                    "time constant puts the same lag into each inner loop",
                    [("ATC_RAT_RLL_FLTE", hz(lag)), ("ATC_RAT_PIT_FLTE", hz(lag)),
                     ("ATC_RAT_YAW_FLTE", hz(lag + 1 / (2 * math.pi * 2))),
                     ("PSC_D_ACC_FLTE", hz(lag + 1 / (2 * math.pi * 20)))]))
    return out


def flatten(groups) -> dict[str, float]:
    return {name: value for _, items in groups for name, value in items}


def _write_parm(path: Path, title: str, groups) -> None:
    lines = [f"# {title}", "# Generated by sim/vehicle_model.py, do not edit by hand", ""]
    for reason, items in groups:
        lines.append(f"# {reason}")
        lines += [f"{n} {value:g}" if abs(value) >= 1e-4 or value == 0 else f"{n} {value:.6f}" for n, value in items]
        lines.append("")
    path.write_text("\n".join(lines))


def write_vehicle_files(v: Vehicle, out_dir: str | Path, *, plant: Vehicle | None = None, literal_power: bool = False,
                        motor_lag: bool = True, dataflash: bool = False,
                        overrides: dict[str, float] | None = None, prefix: str | None = None) -> dict[str, Path]:
    """Write frame JSON and parameter files into out_dir and return their paths.

    plant is the vehicle that gets simulated when it is meant to differ from the spec v
    for which the autopilot is set up (see scaled()).
    """
    plant = plant or v
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    prefix = v.name if prefix is None else prefix
    paths = {"frame": out / f"{prefix}.frame.json", "flight": out / f"{prefix}.flight.parm",
             "sitl": out / f"{prefix}.sitl.parm"}
    paths["frame"].write_text(json.dumps(frame_json(plant, literal_power), indent=2) + "\n")
    _write_parm(paths["flight"], f"{v.title}: ArduCopter 4.7 parameters", flight_params(v))
    sitl = sitl_params(plant, motor_lag, literal_power, dataflash)
    if overrides:
        sitl.append(("Overrides for this run", list(overrides.items())))
    _write_parm(paths["sitl"], f"{v.title}: simulator-only overlay, never load on a real vehicle", sitl)
    return paths


def describe(v: Vehicle) -> str:
    js = frame_json(v)
    f, g = SitlFrame(js), rate_gains(v)
    m = g["RLL"]["margins"]
    lines = [
        f"{v.title}: {v.mass:.2f} kg, disc {v.disc_area * 1e4:.0f} cm2, thrust/weight {v.max_thrust / v.weight:.2f}",
        f"  hover: thrust fraction {v.hover_thrust_fraction:.3f}, ideal/electrical power {v.power_ratio:.3f}",
        f"  frame: refSpd {js['refSpd']:g} m/s at refAngle {js['refAngle']:.2f} deg, SITL areaCd {f.area_cd:.4f} m2 "
        f"(spec {v.cda:.4f}), jet speed at full throttle {f.v_out_max:.1f} m/s",
        f"  roll rate loop: P {g['RLL']['P']} D {g['RLL']['D']}, crossover {m['crossover_rads']:.0f} rad/s, "
        f"phase margin {m['phase_margin_deg']:.0f} deg, gain margin {m['gain_margin']:.1f}",
        "  wind   tilt(spec)  tilt(SITL eq.)  motor command",
    ]
    for w in np.arange(0, v.wind_sweep_max + 0.1, 2 if v.wind_sweep_max < 20 else 4):
        t = f.trim(float(w))
        lines.append(f"  {w:4.0f}   {spec_trim(v, float(w))['tilt_deg']:9.1f}  {t['tilt_deg']:13.1f}  {t['command']:13.2f}")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicles", nargs="*", help="vehicle name or YAML path (default: all)")
    ap.add_argument("--out", type=Path, default=GENERATED_DIR)
    args = ap.parse_args()
    for name in args.vehicles or sorted(p.stem for p in VEHICLE_DIR.glob("*.yaml")):
        v = load_vehicle(name)
        write_vehicle_files(v, args.out)
        print(describe(v), "\n")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
