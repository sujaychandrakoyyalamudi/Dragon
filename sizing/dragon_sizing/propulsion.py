"""One motor + propeller, modelled from thrust-stand data.

Hover power comes straight from measured (thrust, electrical power) points, so
motor, ESC and propeller losses are whatever the bench saw.  Momentum theory is
used only to scale those measurements to other air densities and to forward
flight, which a static thrust stand cannot measure.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq

from .atmosphere import RHO0

# Induced-power factor: real rotors lose ~15 % more than the ideal actuator disc
# (tip loss, non-uniform inflow).  Standard helicopter-theory value.
KAPPA = 1.15


@dataclass(frozen=True)
class BenchPoint:
    thrust_n: float
    power_w: float  # electrical power into the ESC


@dataclass(frozen=True)
class PropulsionUnit:
    name: str
    prop_diameter_m: float
    prop_pitch_m: float
    blades: int
    motor_mass_kg: float
    prop_mass_kg: float
    kv: float
    bench_voltage: float
    bench: tuple[BenchPoint, ...]
    source: str = ""
    bench_density: float = RHO0
    # Motor x ESC efficiency; only splits shaft from electrical power for the
    # forward-flight correction, it does not change hover power.
    drive_efficiency: float = 0.80
    # Static propeller thrust coefficient, T = ct * rho * n^2 * D^4 (n in rev/s).
    ct_static: float = 0.11
    # Guard / duct effects relative to the open-prop bench data.
    guard_power_factor: float = 1.0  # electrical power multiplier at equal thrust
    guard_max_thrust_factor: float = 1.0
    # Exponents for scaling full-throttle thrust (see sizing/README.md, "How it works"):
    # a voltage-limited motor speeds up in thin air, so thrust falls slower
    # than density, and thrust rises slower than voltage squared.
    density_exponent: float = 0.6
    voltage_exponent: float = 1.5
    _fit: PchipInterpolator = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        pts = sorted(self.bench, key=lambda p: p.thrust_n)
        if len(pts) < 2:
            raise ValueError(f"{self.name}: need at least two bench points")
        t = np.array([p.thrust_n for p in pts])
        p = np.array([p.power_w for p in pts])
        if np.any(t <= 0) or np.any(p <= 0) or np.any(np.diff(t) <= 0) or np.any(np.diff(p) <= 0):
            raise ValueError(f"{self.name}: bench points must be positive and increasing")
        object.__setattr__(self, "bench", tuple(pts))
        object.__setattr__(self, "_fit", PchipInterpolator(np.log(t), np.log(p)))

    # ---- geometry -------------------------------------------------------
    @property
    def disk_area(self) -> float:
        return math.pi * self.prop_diameter_m**2 / 4.0

    # ---- static (hover) behaviour --------------------------------------
    @property
    def bench_max_thrust(self) -> float:
        return self.bench[-1].thrust_n

    def max_thrust(self, rho: float = RHO0, voltage: float | None = None) -> float:
        v = self.bench_voltage if voltage is None else voltage
        return (
            self.bench_max_thrust
            * self.guard_max_thrust_factor
            * (rho / self.bench_density) ** self.density_exponent
            * (v / self.bench_voltage) ** self.voltage_exponent
        )

    def _bench_power(self, thrust_n: float) -> float:
        """Electrical power at bench density for a static thrust (log-log fit)."""
        lo, hi = self.bench[0], self.bench[-1]
        if thrust_n <= 0.0:
            return 0.0
        if thrust_n < lo.thrust_n:
            # Below the data: hold the overall efficiency of the lowest point.
            return lo.power_w * (thrust_n / lo.thrust_n) ** 1.5
        if thrust_n > hi.thrust_n:
            # Above the data: continue with the local slope (>= 1.5).
            slope = max(1.5, float(self._fit.derivative()(math.log(hi.thrust_n))))
            return hi.power_w * (thrust_n / hi.thrust_n) ** slope
        return float(math.exp(self._fit(math.log(thrust_n))))

    def electrical_power(self, thrust_n: float, rho: float = RHO0) -> float:
        """Electrical power to hold a static thrust at air density ``rho``.

        At equal thrust, thinner air needs the same torque at a higher speed,
        so power scales with 1/sqrt(rho) exactly as ideal power does.
        """
        return self._bench_power(thrust_n) * math.sqrt(self.bench_density / rho) * self.guard_power_factor

    def ideal_power(self, thrust_n: float, rho: float = RHO0) -> float:
        return thrust_n**1.5 / math.sqrt(2.0 * rho * self.disk_area)

    def overall_efficiency(self, thrust_n: float) -> float:
        """Ideal actuator-disc power divided by measured electrical power."""
        return self.ideal_power(thrust_n, self.bench_density) / self.electrical_power(thrust_n, self.bench_density)

    def grams_per_watt(self, thrust_n: float, rho: float = RHO0) -> float:
        return thrust_n / 9.80665 * 1000.0 / self.electrical_power(thrust_n, rho)

    def tip_speed(self, thrust_n: float, rho: float = RHO0) -> float:
        n = math.sqrt(thrust_n / (self.ct_static * rho * self.prop_diameter_m**4))
        return math.pi * self.prop_diameter_m * n

    def rpm(self, thrust_n: float, rho: float = RHO0) -> float:
        return self.tip_speed(thrust_n, rho) / (math.pi * self.prop_diameter_m) * 60.0

    # ---- forward flight --------------------------------------------------
    def induced_velocity(self, thrust_n: float, v_inplane: float, v_axial: float, rho: float = RHO0) -> float:
        """Glauert momentum theory; ``v_axial`` > 0 means air arriving from above."""
        vh2 = thrust_n / (2.0 * rho * self.disk_area)
        if thrust_n <= 0.0:
            return 0.0
        vh = math.sqrt(vh2)
        if v_inplane == 0.0 and v_axial == 0.0:
            return vh

        def residual(vi: float) -> float:
            return vi - vh2 / math.hypot(v_inplane, v_axial + vi)

        return float(brentq(residual, 1e-9, vh * 1.000001))

    def rpm_ratio_in_flow(self, thrust_n: float, v_axial: float, rho: float = RHO0) -> float:
        """How much faster a fixed-pitch prop must turn to keep its thrust when air arrives from above.

        Same first-order model as max_thrust_in_flow: T ~ n^2 (1 - J/J0) with J = v_axial / (n D),
        so n^2 - (v_axial / (J0 D)) n - n_static^2 = 0.
        """
        if thrust_n <= 0.0 or v_axial <= 0.0:
            return 1.0
        n0 = self.tip_speed(thrust_n, rho) / (math.pi * self.prop_diameter_m)
        j0 = max(0.5, 1.25 * self.prop_pitch_m / self.prop_diameter_m)
        a = v_axial / (j0 * self.prop_diameter_m)
        return 0.5 * (a + math.sqrt(a * a + 4.0 * n0 * n0)) / n0

    def flight_power(self, thrust_n: float, v_inplane: float, v_axial: float, rho: float = RHO0) -> float:
        """Electrical power in forward flight (per rotor).

        shaft = kappa*T*v_i (induced) + T*v_axial (work against drag)
                + profile * (rpm ratio)^3 * (1 + 4.65 mu^2)
        The profile term is what is left of the measured hover shaft power
        after removing ideal induced power; it never goes below 10 %. It grows
        with the cube of the rpm, and a fixed-pitch prop has to spin faster to
        keep its thrust when the wind blows down through the tilted disc.
        """
        if thrust_n <= 0.0:
            return 0.0
        hover_elec = self.electrical_power(thrust_n, rho)
        hover_shaft = hover_elec * self.drive_efficiency
        vh = math.sqrt(thrust_n / (2.0 * rho * self.disk_area))
        induced_hover = KAPPA * thrust_n * vh
        profile = max(hover_shaft - induced_hover, 0.10 * hover_shaft)
        kappa_eff = (hover_shaft - profile) / (thrust_n * vh)
        vi = self.induced_velocity(thrust_n, v_inplane, v_axial, rho)
        faster = self.rpm_ratio_in_flow(thrust_n, v_axial, rho)
        mu = v_inplane / (self.tip_speed(thrust_n, rho) * faster)
        shaft = (kappa_eff * thrust_n * vi + thrust_n * max(v_axial, 0.0)
                 + profile * faster**3 * (1.0 + 4.65 * mu * mu))
        return shaft / self.drive_efficiency

    def max_thrust_in_flow(self, v_axial: float, rho: float = RHO0, voltage: float | None = None) -> float:
        """Full-throttle thrust with air flowing down through the disc.

        Fixed-pitch thrust falls roughly linearly with advance ratio and
        reaches zero near J0 = 1.25 * pitch/diameter (first-order model).
        """
        t_static = self.max_thrust(rho, voltage)
        if v_axial <= 0.0:
            return t_static
        n_max = self.tip_speed(t_static, rho) / (math.pi * self.prop_diameter_m)
        j0 = max(0.5, 1.25 * self.prop_pitch_m / self.prop_diameter_m)
        v0 = j0 * n_max * self.prop_diameter_m
        return t_static * max(0.0, 1.0 - v_axial / v0)
