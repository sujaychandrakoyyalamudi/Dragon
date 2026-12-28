"""Battery pack model: energy, sag and the limits the autopilot enforces."""

from __future__ import annotations

from dataclasses import dataclass, replace

# Open-circuit volts per cell with 20 % of the charge left, and how much the
# internal resistance has grown by then (typical discharge curves).
END_CELL_V = {"liion": 3.42, "lipo": 3.70}
END_RESISTANCE_FACTOR = 1.15
# Lowest loaded volts per cell the autopilot lets the pack reach for more than
# a few seconds (MOT_BAT_VOLT_MIN in ardupilot/params/20_batt_*.parm).
LIMITER_CELL_V = {"liion": 2.7, "lipo": 3.3}
# A pack at 0 C: resistance doubles; a Li-ion cell also gives less charge.
COLD_RESISTANCE_FACTOR = 2.0
COLD_CAPACITY_FACTOR = {"liion": 0.86, "lipo": 0.90}


@dataclass(frozen=True)
class Battery:
    name: str
    chemistry: str  # "lipo" or "liion"
    cells: int
    capacity_ah: float
    mass_kg: float
    resistance_ohm: float  # whole pack, including leads
    max_continuous_a: float  # the cells' rating
    usable_fraction: float  # of rated capacity, down to the landing reserve
    nominal_cell_v: float = 3.7
    full_cell_v: float = 4.2
    autopilot_current_a: float | None = None  # MOT_BAT_CURR_MAX; the cells' rating if not given
    limiter_cell_v: float | None = None  # MOT_BAT_VOLT_MIN per cell; by chemistry if not given
    open_cell_v: float | None = None  # open-circuit volts per cell in the state evaluated; nominal if not given
    capacity_factor: float = 1.0  # share of the rated charge the pack gives (cold)

    @property
    def nominal_v(self) -> float:
        return self.cells * self.nominal_cell_v

    @property
    def full_v(self) -> float:
        return self.cells * self.full_cell_v

    @property
    def ocv(self) -> float:
        """Open-circuit voltage in the state being evaluated (mid pack unless changed)."""
        return self.cells * (self.nominal_cell_v if self.open_cell_v is None else self.open_cell_v)

    @property
    def floor_v(self) -> float:
        cell = LIMITER_CELL_V[self.chemistry] if self.limiter_cell_v is None else self.limiter_cell_v
        return self.cells * cell

    @property
    def limit_a(self) -> float:
        return self.max_continuous_a if self.autopilot_current_a is None else self.autopilot_current_a

    @property
    def floor_current_a(self) -> float:
        """Current at which the loaded pack sits exactly at the limiter voltage."""
        return max(0.0, (self.ocv - self.floor_v) / self.resistance_ohm)

    @property
    def current_cap_a(self) -> float:
        """What ArduCopter lets the pack deliver for more than a few seconds:
        min(MOT_BAT_CURR_MAX, (rest voltage - MOT_BAT_VOLT_MIN) / resistance)."""
        return min(self.limit_a, self.floor_current_a)

    @property
    def energy_wh(self) -> float:
        return self.nominal_v * self.capacity_ah * self.capacity_factor

    @property
    def usable_wh(self) -> float:
        return self.energy_wh * self.usable_fraction

    def power_at(self, current_a: float) -> float:
        return current_a * (self.ocv - current_a * self.resistance_ohm)

    def end_of_pack(self) -> "Battery":
        """The same pack with 20 % of its charge left."""
        return replace(self, open_cell_v=END_CELL_V[self.chemistry],
                       resistance_ohm=self.resistance_ohm * END_RESISTANCE_FACTOR)

    def cold(self) -> "Battery":
        """The same pack at about 0 C."""
        return replace(self, resistance_ohm=self.resistance_ohm * COLD_RESISTANCE_FACTOR,
                       capacity_factor=self.capacity_factor * COLD_CAPACITY_FACTOR[self.chemistry])

    def loaded_voltage(self, power_w: float, open_circuit_v: float | None = None) -> float:
        """Terminal voltage while delivering ``power_w`` (constant-power load).

        Solves V = Voc - (P/V) R.  Raises if the pack cannot deliver the power.
        """
        voc = self.ocv if open_circuit_v is None else open_circuit_v
        disc = voc * voc - 4.0 * self.resistance_ohm * power_w
        if disc < 0.0:
            raise ValueError(f"{self.name}: cannot deliver {power_w:.0f} W")
        return 0.5 * (voc + disc**0.5)

    def current(self, power_w: float, open_circuit_v: float | None = None) -> float:
        return power_w / self.loaded_voltage(power_w, open_circuit_v)
