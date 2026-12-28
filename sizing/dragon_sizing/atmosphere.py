"""International Standard Atmosphere (troposphere) air density."""

from __future__ import annotations

RHO0 = 1.225  # kg/m^3, sea level, 15 C
G0 = 9.80665  # m/s^2
_T0 = 288.15  # K
_LAPSE = 0.0065  # K/m
_R = 287.05287  # J/(kg K)
_P0 = 101325.0  # Pa


def air_density(altitude_m: float = 0.0, delta_t_c: float = 0.0) -> float:
    """Density at a pressure altitude, optionally warmer/colder than ISA.

    ``delta_t_c`` is the offset from the standard temperature at that altitude
    (a hot desert day at +20 C thins the air by a further ~7 %).
    """
    if not -500.0 <= altitude_m <= 11000.0:
        raise ValueError("altitude outside the troposphere model")
    t_std = _T0 - _LAPSE * altitude_m
    pressure = _P0 * (t_std / _T0) ** (G0 / (_LAPSE * _R))
    return pressure / (_R * (t_std + delta_t_c))
