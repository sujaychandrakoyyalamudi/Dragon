"""Battery pack model: energy, sag and limits."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Battery:
    name: str
    chemistry: str  # "lipo" or "liion"
    cells: int
    capacity_ah: float
    mass_kg: float
    resistance_ohm: float  # whole pack, including leads
    max_continuous_a: float
    usable_fraction: float  # of rated capacity, down to the landing reserve
    nominal_cell_v: float = 3.7
    full_cell_v: float = 4.2

    @property
    def nominal_v(self) -> float:
        return self.cells * self.nominal_cell_v

    @property
    def full_v(self) -> float:
        return self.cells * self.full_cell_v

    @property
    def energy_wh(self) -> float:
        return self.nominal_v * self.capacity_ah

    @property
    def usable_wh(self) -> float:
        return self.energy_wh * self.usable_fraction

    def loaded_voltage(self, power_w: float, open_circuit_v: float | None = None) -> float:
        """Terminal voltage while delivering ``power_w`` (constant-power load).

        Solves V = Voc - (P/V) R.  Raises if the pack cannot deliver the power.
        """
        voc = self.nominal_v if open_circuit_v is None else open_circuit_v
        disc = voc * voc - 4.0 * self.resistance_ohm * power_w
        if disc < 0.0:
            raise ValueError(f"{self.name}: cannot deliver {power_w:.0f} W")
        return 0.5 * (voc + disc**0.5)

    def current(self, power_w: float, open_circuit_v: float | None = None) -> float:
        return power_w / self.loaded_voltage(power_w, open_circuit_v)
