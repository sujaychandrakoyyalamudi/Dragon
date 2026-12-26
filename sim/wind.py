"""Wind seen by a hovering vehicle: steady wind + Dryden turbulence + scripted 1-cosine gusts.

SITL has its own SIM_WIND_TURB, but its spectrum is nearly white (the energy sits far above
the frequencies that move a drone), so it does not test position hold. This module produces
the low-frequency gustiness that does, and the harness feeds the result to SITL's steady wind
parameters 20 times per simulated second.

Turbulence follows the low-altitude Dryden model of MIL-F-8785C. It is generated once as a
frozen spatial field and carried past the vehicle by the mean wind (Taylor's hypothesis), so a
seed gives the same gusts in every run and the mean wind may change during flight.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

FT = 0.3048


@dataclass(frozen=True)
class Gust:
    """1-cosine gust: 0 -> peak -> 0 over `duration` seconds, added to the mean wind."""
    start: float                    # sim time [s]
    duration: float                 # total length [s]
    peak: float                     # extra speed at the middle [m/s]
    direction: float | None = None  # direction it comes from [deg]; None = along the mean wind

    def speed(self, t: float) -> float:
        x = (t - self.start) / self.duration
        return 0.5 * self.peak * (1 - math.cos(2 * math.pi * x)) if 0 < x < 1 else 0.0


def dryden_scales(height_m: float) -> tuple[float, float, float]:
    """Horizontal length scale [m], vertical length scale [m], sigma_w / sigma_u at a height."""
    h = max(height_m / FT, 10.0)
    k = 0.177 + 0.000823 * h
    return h / k ** 1.2 * FT, h * FT, k ** 0.4


class TurbulenceField:
    """Unit-variance Dryden series over distance, periodic, for u (along), v (across), w (up)."""

    def __init__(self, height_m: float = 15.0, seed: int = 1, length_m: float = 8192.0, dx: float = 0.25):
        l_h, l_w, self.w_ratio = dryden_scales(height_m)
        self.length, self.dx = length_m, dx
        n = int(length_m / dx)
        omega = 2 * np.pi * np.fft.rfftfreq(n, dx)          # rad/m
        rng = np.random.default_rng(seed)

        def series(psd):
            spectrum = np.sqrt(psd) * np.exp(2j * np.pi * rng.random(len(omega)))
            spectrum[0] = 0
            x = np.fft.irfft(spectrum, n)
            return x / x.std()

        def lateral(scale):
            a = (scale * omega) ** 2
            return (1 + 3 * a) / (1 + a) ** 2

        self.u = series(1 / (1 + (l_h * omega) ** 2))
        self.v = series(lateral(l_h))
        self.w = series(lateral(l_w)) * self.w_ratio

    def at(self, distance_m: float) -> tuple[float, float, float]:
        s = (distance_m % self.length) / self.dx
        i = int(s)
        f, j = s - i, (i + 1) % len(self.u)
        i %= len(self.u)
        return tuple(float(a[i] * (1 - f) + a[j] * f) for a in (self.u, self.v, self.w))


class WindModel:
    """Total wind velocity as a function of time. Speeds in m/s, directions in degrees "from"."""

    def __init__(self, height_m: float = 15.0, seed: int = 1):
        self.speed = 0.0
        self.direction = 270.0
        self.vertical = 0.0             # updraft positive
        self.intensity = 0.0            # sigma_u / mean speed
        self.gusts: list[Gust] = []
        self._field = TurbulenceField(height_m, seed)
        self._distance = 0.0
        self._last_t: float | None = None

    def set(self, speed=None, direction_from=None, turbulence=None, vertical=None) -> None:
        self.speed = self.speed if speed is None else float(speed)
        self.direction = self.direction if direction_from is None else float(direction_from)
        self.intensity = self.intensity if turbulence is None else float(turbulence)
        self.vertical = self.vertical if vertical is None else float(vertical)

    def velocity(self, t: float) -> tuple[float, float, float]:
        """Velocity of the air, north/east/down [m/s]."""
        if self._last_t is not None:
            self._distance += self.speed * max(t - self._last_t, 0.0)
        self._last_t = t
        sigma = self.intensity * self.speed
        u, v, w = (sigma * x for x in self._field.at(self._distance)) if sigma > 0 else (0.0, 0.0, 0.0)
        a = math.radians(self.direction)
        along = self.speed + u
        north = -math.cos(a) * along + math.sin(a) * v      # wind blows towards direction + 180
        east = -math.sin(a) * along - math.cos(a) * v
        down = -(self.vertical + w)
        for g in self.gusts:
            s = g.speed(t)
            if s:
                b = a if g.direction is None else math.radians(g.direction)
                north -= math.cos(b) * s
                east -= math.sin(b) * s
        return north, east, down
