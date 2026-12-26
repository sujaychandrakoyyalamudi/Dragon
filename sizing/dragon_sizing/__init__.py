"""Dragon sizing model: propulsion, mass budget, hover and wind-hold performance.

All quantities are SI unless a name carries a unit suffix (``_g``, ``_mm``,
``_deg``, ``_wh``).  The model is deliberately small and explicit so that every
number in the design documents can be traced to a formula here.
"""

from .atmosphere import air_density
from .battery import Battery
from .performance import (
    HoverResult,
    WindTrim,
    available_thrust,
    full_throttle,
    hover,
    max_wind,
    wind_sweep,
    wind_trim,
)
from .propulsion import BenchPoint, PropulsionUnit
from .vehicle import Vehicle, load_vehicle

__all__ = [
    "air_density",
    "Battery",
    "BenchPoint",
    "PropulsionUnit",
    "Vehicle",
    "load_vehicle",
    "HoverResult",
    "WindTrim",
    "hover",
    "full_throttle",
    "available_thrust",
    "wind_trim",
    "wind_sweep",
    "max_wind",
]
