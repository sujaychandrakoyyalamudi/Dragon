"""Hover and wind-hold performance of a Vehicle.

Holding position in a steady wind V is the same as flying at airspeed V, so
"wind hold" below is a level-flight trim: thrust tilted by ``tilt`` balances
weight, airframe drag, phone drag and rotor in-plane drag.

Sign conventions: the vehicle leans into the wind by ``tilt`` >= 0; the phone
is held by its cradle at the camera angle, so its drag does not depend on
vehicle tilt.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from scipy.optimize import brentq

from .atmosphere import RHO0
from .vehicle import GRAV, Vehicle


@dataclass(frozen=True)
class FullThrottle:
    thrust_n: float
    power_w: float
    voltage: float
    current_a: float
    limited_by: str  # "motor" (full throttle reached), "pack_voltage" or "current_limit"


@dataclass(frozen=True)
class HoverResult:
    mass_kg: float
    rho: float
    thrust_per_rotor_n: float
    power_w: float  # total electrical, including avionics
    current_a: float
    grams_per_watt: float  # propulsion only
    overall_efficiency: float
    disk_loading: float  # N/m^2
    rpm: float
    thrust_to_weight: float  # burst: full throttle, pack not pulled below the limiter voltage
    thrust_to_weight_continuous: float  # what the autopilot's current limiter lets it hold
    hover_thrust_fraction: float
    endurance_min: float  # hover, full pack down to the landing reserve
    filming_min: float  # hover until the low-battery return starts, less take-off and return
    full_throttle: FullThrottle


@dataclass(frozen=True)
class WindTrim:
    wind: float
    rho: float
    tilt_deg: float
    thrust_n: float
    thrust_fraction: float  # of full-throttle thrust available in that flow
    power_w: float
    current_a: float
    endurance_min: float
    drag_body_n: float
    drag_phone_n: float
    drag_rotor_n: float
    tilt_ok: bool
    thrust_ok: bool
    current_ok: bool

    @property
    def feasible(self) -> bool:
        return self.tilt_ok and self.thrust_ok and self.current_ok


RETURN_TRIGGER_FRACTION = 0.25  # BATT_LOW_MAH: the drone starts home with this much charge left
TAKEOFF_AND_RETURN_MIN = 1.0


def _static_thrust_for_power(v: Vehicle, power_w: float, rho: float, thrust_hi: float) -> float:
    """Total static thrust whose electrical power (avionics included) is ``power_w``."""

    def over(total: float) -> float:
        return v.rotor_count * v.unit.electrical_power(total / v.rotor_count, rho) + v.avionics_power_w - power_w

    if over(1e-3) >= 0.0:
        return 0.0
    if over(thrust_hi) <= 0.0:
        return thrust_hi
    return float(brentq(over, 1e-3, thrust_hi, xtol=1e-6))


def full_throttle(v: Vehicle, rho: float = RHO0, sustained: bool = False) -> FullThrottle:
    """Highest total thrust, with the pack voltage sagging under its own load.

    Burst (default): what the motors reach for a second or two. The pack is not
    counted on below the limiter voltage (2.7 V per cell for Li-ion): thrust
    that needs a deeper sag is not thrust the pack should be asked for.
    ``sustained``: what can be held, i.e. also inside the autopilot's current
    limit (ArduCopter: min(MOT_BAT_CURR_MAX, (rest voltage - MOT_BAT_VOLT_MIN) / R),
    applied with a time constant of about 5 s).
    """
    b, n = v.battery, v.rotor_count
    voc, r = b.ocv, b.resistance_ohm

    def demand(volts: float) -> tuple[float, float]:
        t_unit = v.unit.max_thrust(rho, volts)
        return n * v.unit.electrical_power(t_unit, rho) + v.avionics_power_w, n * t_unit

    def mismatch(volts: float) -> float:
        return voc - volts - r * demand(volts)[0] / volts

    i_max, reason = b.floor_current_a, "pack_voltage"
    if sustained and b.limit_a < i_max:
        i_max, reason = b.limit_a, "current_limit"
    v_at_limit = voc - i_max * r
    if mismatch(v_at_limit) >= 0.0:  # full throttle is reached before the limit
        volts = float(brentq(mismatch, v_at_limit, voc, xtol=1e-6)) if mismatch(voc) < 0.0 else voc
        power, thrust = demand(volts)
        return FullThrottle(thrust, power, volts, power / volts, "motor")
    power = b.power_at(i_max)
    thrust = _static_thrust_for_power(v, power, rho, demand(v_at_limit)[1])
    return FullThrottle(thrust, power, v_at_limit, i_max, reason)


def hover(v: Vehicle, rho: float = RHO0) -> HoverResult:
    t_unit = v.weight_n / v.rotor_count
    prop_power = v.rotor_count * v.unit.electrical_power(t_unit, rho)
    power = prop_power + v.avionics_power_w
    ft = full_throttle(v, rho)
    return HoverResult(
        mass_kg=v.mass_kg,
        rho=rho,
        thrust_per_rotor_n=t_unit,
        power_w=power,
        current_a=v.battery.current(power),
        grams_per_watt=v.mass_kg * 1000.0 / prop_power,
        overall_efficiency=v.rotor_count * v.unit.ideal_power(t_unit, rho) / prop_power,
        disk_loading=v.weight_n / v.disk_area_total,
        rpm=v.unit.rpm(t_unit, rho),
        thrust_to_weight=ft.thrust_n / v.weight_n,
        thrust_to_weight_continuous=full_throttle(v, rho, sustained=True).thrust_n / v.weight_n,
        hover_thrust_fraction=v.weight_n / ft.thrust_n,
        endurance_min=v.battery.usable_wh / power * 60.0,
        filming_min=max(0.0, v.battery.energy_wh * (1.0 - RETURN_TRIGGER_FRACTION) / power * 60.0 - TAKEOFF_AND_RETURN_MIN),
        full_throttle=ft,
    )


def available_thrust(v: Vehicle, v_inplane: float, v_axial: float, rho: float = RHO0) -> float:
    """Total thrust that can be HELD in this airflow: the smaller of what the
    motors reach at full throttle and what the autopilot's battery limiter
    allows, given what thrust costs electrically in that airflow."""
    b, n = v.battery, v.rotor_count
    ft = full_throttle(v, rho)
    motor = n * v.unit.max_thrust_in_flow(v_axial, rho, ft.voltage)
    p_cap = b.power_at(b.current_cap_a)

    def over(total: float) -> float:
        return n * v.unit.flight_power(total / n, v_inplane, v_axial, rho) + v.avionics_power_w - p_cap

    if motor <= 1e-3 or over(1e-3) >= 0.0:
        return 0.0
    if over(motor) <= 0.0:
        return motor
    return float(brentq(over, 1e-3, motor, xtol=1e-6))


def _forces(v: Vehicle, wind: float, rho: float, tilt: float, look_down: float):
    """Thrust that balances the vertical forces at ``tilt``, and what is left
    over horizontally (zero at trim)."""
    q = 0.5 * rho * wind * wind
    c, s = math.cos(tilt), math.sin(tilt)
    drag_body = q * (v.cda_x * c * c + v.cda_z * s * s)
    lift_body = q * s * c * (v.cda_x - v.cda_z)
    plate = q * v.phone_cd * v.phone.face_area * math.cos(look_down)
    drag_phone = plate * math.cos(look_down)
    lift_phone = plate * math.sin(look_down)
    # Rotor in-plane drag H = kh * sqrt(T) acts along the disc: it opposes the
    # wind (H cos) and, with the disc leaning into the wind, lifts a little (H sin).
    kh = v.k_momentum * math.sqrt(rho * v.disk_area_total) * wind * c
    # Vertical balance is a quadratic in sqrt(T): c*T + kh*s*sqrt(T) = W - lifts.
    need = v.weight_n - lift_body - lift_phone
    root_t = (-kh * s + math.sqrt((kh * s) ** 2 + 4.0 * c * need)) / (2.0 * c)
    thrust = root_t * root_t
    h = kh * root_t
    fx = thrust * s - drag_body - drag_phone - h * c
    return fx, thrust, drag_body, drag_phone, h * c


def wind_trim(v: Vehicle, wind: float, rho: float = RHO0, look_down_deg: float = 0.0) -> WindTrim:
    look = math.radians(look_down_deg)
    hi = math.radians(89.0)
    if wind <= 0.0:
        tilt = 0.0
    else:
        if _forces(v, wind, rho, hi, look)[0] <= 0.0:
            raise RuntimeError(f"{v.name}: no trim at {wind} m/s")
        tilt = float(brentq(lambda th: _forces(v, wind, rho, th, look)[0], 0.0, hi, xtol=1e-10))
    _, thrust, d_body, d_phone, d_rotor = _forces(v, wind, rho, tilt, look)

    t_unit = thrust / v.rotor_count
    v_in, v_ax = wind * math.cos(tilt), wind * math.sin(tilt)
    power = v.rotor_count * v.unit.flight_power(t_unit, v_in, v_ax, rho) + v.avionics_power_w
    try:
        current = v.battery.current(power)
    except ValueError:
        current = math.inf
    available = available_thrust(v, v_in, v_ax, rho)
    frac = thrust / available if available > 0 else math.inf
    return WindTrim(
        wind=wind,
        rho=rho,
        tilt_deg=math.degrees(tilt),
        thrust_n=thrust,
        thrust_fraction=frac,
        power_w=power,
        current_a=current,
        endurance_min=v.battery.usable_wh / power * 60.0,
        drag_body_n=d_body,
        drag_phone_n=d_phone,
        drag_rotor_n=d_rotor,
        tilt_ok=math.degrees(tilt) <= v.tilt_limit_deg + 1e-9,
        thrust_ok=frac <= v.thrust_margin + 1e-9,
        current_ok=current <= v.battery.current_cap_a + 1e-9,
    )


def wind_sweep(v: Vehicle, winds, rho: float = RHO0, look_down_deg: float = 0.0) -> list[WindTrim]:
    return [wind_trim(v, float(w), rho, look_down_deg) for w in winds]


def max_wind(v: Vehicle, rho: float = RHO0, look_down_deg: float = 0.0, v_hi: float = 60.0) -> dict[str, float]:
    """Highest steady wind that can be held, per limiting criterion (m/s)."""

    def limit(metric) -> float:
        def f(wind: float) -> float:
            try:
                value = metric(wind_trim(v, wind, rho, look_down_deg))
            except RuntimeError:
                return 1.0  # no trim: past the limit
            return max(-1e6, min(1e6, value))  # keep the root finder away from inf

        if f(0.0) > 0.0:
            return 0.0
        if f(v_hi) < 0.0:
            return v_hi
        return float(brentq(f, 0.0, v_hi, xtol=1e-3))

    out = {
        "tilt": limit(lambda t: t.tilt_deg - v.tilt_limit_deg),
        "thrust": limit(lambda t: t.thrust_fraction - v.thrust_margin),
        "current": limit(lambda t: t.current_a - v.battery.current_cap_a),
    }
    out["hold"] = min(out.values())
    out["limited_by"] = min(("tilt", "thrust", "current"), key=lambda k: out[k])
    return out
