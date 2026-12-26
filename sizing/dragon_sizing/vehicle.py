"""Vehicle definition: mass budget, propulsion, battery and drag."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

from .battery import Battery
from .propulsion import BenchPoint, PropulsionUnit

GRAV = 9.80665
ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class Phone:
    name: str
    mass_kg: float
    length_m: float  # long edge
    width_m: float  # short edge
    thickness_m: float

    @property
    def face_area(self) -> float:
        return self.length_m * self.width_m


@dataclass(frozen=True)
class Vehicle:
    name: str
    rotor_count: int
    unit: PropulsionUnit
    battery: Battery
    phone: Phone
    fixed_masses_kg: dict[str, float]  # everything except motors, props, battery, phone
    wheelbase_m: float
    # Drag areas of the airframe WITHOUT the phone, along body x (head-on)
    # and body z (seen from above), in m^2.
    cda_x: float
    cda_z: float
    # Rotor in-plane (momentum) drag: H = k * sqrt(rho * A_total * T) * v_inplane.
    # An ideal open actuator disc gives 0.707 and a constant-area duct 1.0; measured open
    # rotors are nearer 0.2-0.3 (ArduPilot SITL default 0.2), ring guards in between.
    k_momentum: float
    phone_cd: float  # flat plate normal to the flow
    avionics_power_w: float
    tilt_limit_deg: float
    # Fraction of full-throttle thrust usable in steady flight; the rest is
    # kept for attitude control.
    thrust_margin: float

    @property
    def mass_breakdown_kg(self) -> dict[str, float]:
        items = dict(self.fixed_masses_kg)
        items["motors"] = self.rotor_count * self.unit.motor_mass_kg
        items["props"] = self.rotor_count * self.unit.prop_mass_kg
        items["battery"] = self.battery.mass_kg
        items["phone"] = self.phone.mass_kg
        return items

    @property
    def mass_kg(self) -> float:
        return sum(self.mass_breakdown_kg.values())

    @property
    def dry_mass_kg(self) -> float:
        """Airframe without phone and battery."""
        return self.mass_kg - self.phone.mass_kg - self.battery.mass_kg

    @property
    def weight_n(self) -> float:
        return self.mass_kg * GRAV

    @property
    def disk_area_total(self) -> float:
        return self.rotor_count * self.unit.disk_area

    def with_changes(self, **kw) -> "Vehicle":
        from dataclasses import replace

        return replace(self, **kw)


def load_unit(name: str, **overrides) -> PropulsionUnit:
    data = yaml.safe_load((ROOT / "bench" / f"{name}.yaml").read_text())
    pts = tuple(BenchPoint(thrust_n=g / 1000.0 * GRAV, power_w=w) for g, w in data.pop("points_g_w"))
    data.pop("notes", None)
    data.update(overrides)
    return PropulsionUnit(
        name=name,
        prop_diameter_m=data.pop("prop_diameter_in") * 0.0254,
        prop_pitch_m=data.pop("prop_pitch_in") * 0.0254,
        motor_mass_kg=data.pop("motor_mass_g") / 1000.0,
        prop_mass_kg=data.pop("prop_mass_g") / 1000.0,
        bench=pts,
        **data,
    )


def load_vehicle(path: str | Path) -> Vehicle:
    path = Path(path)
    if not path.exists():
        path = ROOT / "vehicles" / f"{path}.yaml"
    d = yaml.safe_load(path.read_text())
    b = d["battery"]
    battery = Battery(
        name=b["name"],
        chemistry=b["chemistry"],
        cells=b["cells"],
        capacity_ah=b["capacity_mah"] / 1000.0,
        mass_kg=b["mass_g"] / 1000.0,
        resistance_ohm=b["resistance_mohm"] / 1000.0,
        max_continuous_a=b["max_continuous_a"],
        usable_fraction=b["usable_fraction"],
        nominal_cell_v=b.get("nominal_cell_v", 3.7),
        full_cell_v=b.get("full_cell_v", 4.2),
        autopilot_current_a=b.get("autopilot_current_a"),
        limiter_cell_v=b.get("limiter_cell_v"),
    )
    p = d["phone"]
    phone = Phone(p["name"], p["mass_g"] / 1000.0, p["length_mm"] / 1000.0, p["width_mm"] / 1000.0, p["thickness_mm"] / 1000.0)
    r = d["rotors"]
    unit = load_unit(r["unit"], **r.get("overrides", {}))
    a = d["aero"]
    return Vehicle(
        name=d["name"],
        rotor_count=r["count"],
        unit=unit,
        battery=battery,
        phone=phone,
        fixed_masses_kg={k: v / 1000.0 for k, v in d["masses_g"].items()},
        wheelbase_m=d["wheelbase_mm"] / 1000.0,
        cda_x=a["cda_x"],
        cda_z=a["cda_z"],
        k_momentum=a["k_momentum"],
        phone_cd=a.get("phone_cd", 1.17),
        avionics_power_w=d["avionics_power_w"],
        tilt_limit_deg=d["limits"]["tilt_deg"],
        thrust_margin=d["limits"]["thrust_margin"],
    )
