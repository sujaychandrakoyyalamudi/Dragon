"""Sanity and physics checks for the sizing model (run: pytest sizing/tests)."""

import math
import sys
from pathlib import Path

import pytest
from dataclasses import replace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dragon_sizing import air_density, hover, load_vehicle, max_wind, wind_trim  # noqa: E402
from dragon_sizing.battery import Battery  # noqa: E402
from dragon_sizing.performance import available_thrust, full_throttle  # noqa: E402
from dragon_sizing.propulsion import BenchPoint, PropulsionUnit  # noqa: E402

VEHICLES = ["dragon_s", "dragon_l"]


def test_isa_density():
    assert air_density(0) == pytest.approx(1.225, rel=1e-3)
    assert air_density(2000) == pytest.approx(1.0066, rel=2e-3)
    assert air_density(4000) == pytest.approx(0.8194, rel=2e-3)
    assert air_density(0, 20) < air_density(0)


def _ideal_unit(eff=0.5):
    d = 0.1778
    area = math.pi * d * d / 4
    pts = tuple(BenchPoint(t, t**1.5 / math.sqrt(2 * 1.225 * area) / eff) for t in (1.0, 3.0, 8.0, 20.0))
    return PropulsionUnit("ideal", d, 0.1, 3, 0.05, 0.008, 1300, 24.0, pts)


def test_bench_fit_reproduces_points_and_efficiency():
    u = _ideal_unit(0.5)
    for pt in u.bench:
        assert u.electrical_power(pt.thrust_n) == pytest.approx(pt.power_w, rel=1e-9)
    for t in (0.3, 2.0, 5.0, 12.0, 30.0):  # inside and outside the data
        assert u.overall_efficiency(t) == pytest.approx(0.5, rel=1e-6)


def test_power_scales_with_inverse_sqrt_density():
    u = _ideal_unit()
    assert u.electrical_power(5.0, 0.6125) == pytest.approx(u.electrical_power(5.0) * math.sqrt(2), rel=1e-9)


def test_glauert_limits():
    u = _ideal_unit()
    t = 5.0
    vh = math.sqrt(t / (2 * 1.225 * u.disk_area))
    assert u.induced_velocity(t, 0, 0) == pytest.approx(vh)
    # High-speed limit: v_i -> vh^2 / V
    assert u.induced_velocity(t, 60.0, 0) == pytest.approx(vh * vh / 60.0, rel=2e-2)
    # Induced velocity falls monotonically with edgewise speed
    vi = [u.induced_velocity(t, v, 0) for v in (0, 2, 5, 10, 20)]
    assert all(a > b for a, b in zip(vi, vi[1:]))
    # Forward-flight power equals hover power at zero speed
    assert u.flight_power(t, 0, 0) == pytest.approx(u.electrical_power(t), rel=1e-6)
    # air arriving from above: the prop spins faster, so power rises by more than the work against drag
    assert u.rpm_ratio_in_flow(t, 0.0) == 1.0
    assert u.rpm_ratio_in_flow(t, 8.0) > 1.1
    climb = [u.flight_power(t, 0, v) for v in (0, 4, 8, 12)]
    assert all(a < b for a, b in zip(climb, climb[1:]))
    # ... and by more than momentum theory alone (induced + work against drag) would give
    vi8 = u.induced_velocity(t, 0, 8.0)
    assert climb[2] > u.flight_power(t, 0, 0) + t * (vi8 + 8.0 - vh) / u.drive_efficiency


def test_battery_constant_power_sag():
    b = Battery("t", "lipo", 6, 2.0, 0.3, 0.05, 100, 0.8)
    v = b.loaded_voltage(400)
    assert v * (b.nominal_v - v) / b.resistance_ohm == pytest.approx(400, rel=1e-9)
    with pytest.raises(ValueError):
        b.loaded_voltage(b.nominal_v**2 / (4 * b.resistance_ohm) * 1.01)


@pytest.mark.parametrize("name", VEHICLES)
def test_zero_wind_trim_is_hover(name):
    v = load_vehicle(name)
    h, t = hover(v), wind_trim(v, 0.0)
    assert t.tilt_deg == pytest.approx(0.0, abs=1e-3)
    assert t.thrust_n == pytest.approx(v.weight_n, rel=1e-6)
    assert t.power_w == pytest.approx(h.power_w, rel=1e-6)


@pytest.mark.parametrize("name", VEHICLES)
def test_trim_balances_forces_and_tilt_grows_with_wind(name):
    v = load_vehicle(name)
    prev = -1.0
    for w in (2, 5, 8, 12, 16):
        t = wind_trim(v, w)
        drag = t.drag_body_n + t.drag_phone_n + t.drag_rotor_n
        assert t.thrust_n * math.sin(math.radians(t.tilt_deg)) == pytest.approx(drag, rel=1e-5)
        assert t.tilt_deg > prev
        prev = t.tilt_deg


@pytest.mark.parametrize("name", VEHICLES)
def test_full_throttle_is_self_consistent(name):
    v = load_vehicle(name)
    for veh in (v, replace(v, battery=v.battery.end_of_pack()), replace(v, battery=v.battery.cold())):
        b = veh.battery
        burst, held = full_throttle(veh), full_throttle(veh, sustained=True)
        for ft in (burst, held):
            assert ft.voltage == pytest.approx(b.ocv - ft.current_a * b.resistance_ohm, rel=1e-4)
            assert ft.power_w == pytest.approx(ft.voltage * ft.current_a, rel=1e-6)
            assert ft.voltage >= b.floor_v - 1e-6          # the pack is never counted on below the limiter voltage
        assert held.current_a <= b.current_cap_a * 1.0001  # nor beyond what the autopilot lets it deliver
        assert held.thrust_n <= burst.thrust_n * 1.0001


@pytest.mark.parametrize("name", ["dragon_s", "dragon_l"])
def test_end_of_pack_and_cold_never_help(name):
    v = load_vehicle(name)
    mid = hover(v)
    for worse in (replace(v, battery=v.battery.end_of_pack()), replace(v, battery=v.battery.cold())):
        h = hover(worse)
        assert h.thrust_to_weight <= mid.thrust_to_weight + 1e-9
        assert h.thrust_to_weight_continuous <= mid.thrust_to_weight_continuous + 1e-9
        assert max_wind(worse)["thrust"] <= max_wind(v)["thrust"] + 1e-3
    # The design must still fly properly at the end of the pack: more than 1.5 times its weight, held.
    assert hover(replace(v, battery=v.battery.end_of_pack())).thrust_to_weight_continuous > 1.5
    assert mid.filming_min < mid.endurance_min


def test_packs_of_dragon_s():
    """Dragon-S has one pack, the LiPo. The Li-ion pack that was dropped stays in the list for the comparison."""
    import yaml
    from pathlib import Path
    from run_sizing import end_of_pack, with_pack
    base = load_vehicle("dragon_s")
    options = yaml.safe_load((Path(__file__).resolve().parents[1] / "options.yaml").read_text())
    assert [(o["pack"], o["capacity_mah"]) for o in options["dragon_s"] if "pack" in o] == [("lipo", 1800)]
    assert [(o["pack"], o["capacity_mah"]) for o in options["dragon_l"] if "pack" in o] == [("liion", 4500), ("lipo", 2200)]
    lipo = with_pack(base, options["dragon_s"][0])
    assert lipo.battery == base.battery and lipo.tilt_limit_deg == 35      # the vehicle file names the same pack
    # LiPo: it leans to its limit before it runs out of thrust, at any height, to the end of its charge.
    # With the guards over its propellers it holds 2.1 times its weight at sea level, 1.95 at 2000 m and
    # 1.8 at 4000 m. Its lean limit with a quarter of the thrust kept for control needs 1.63.
    assert 1 / math.cos(math.radians(lipo.tilt_limit_deg)) / lipo.thrust_margin < 1.65
    for alt, least in ((0, 2.0), (2000, 1.9), (4000, 1.75)):
        for v in (lipo, end_of_pack(lipo)):
            m = max_wind(v, air_density(alt))
            assert m["hold"] > 11.0 and m["limited_by"] == "tilt", (alt, m)
            assert hover(v, air_density(alt)).thrust_to_weight_continuous > least
    assert 2.8 < hover(lipo).filming_min < 3.5
    # Why the Li-ion pack was dropped: the drone came out far heavier than planned, and near its end
    # that pack holds less than 1.5 times the weight. At 2000 m it has no thrust to spare there at all.
    dropped = with_pack(base, next(o for o in options["dragon_s"] if o["chemistry"] == "liion"))
    assert 1.1 < hover(end_of_pack(dropped)).thrust_to_weight_continuous < 1.5
    assert max_wind(end_of_pack(dropped), air_density(2000))["hold"] < 1.0
    assert hover(dropped).filming_min > 5.0                                 # what it would have given: time


@pytest.mark.parametrize("name,target", [("dragon_s", 8.0), ("dragon_l", 15.0)])
def test_design_wind_is_held_at_the_end_of_the_pack(name, target):
    v = load_vehicle(name)
    assert max_wind(replace(v, battery=v.battery.end_of_pack()))["hold"] > target


def test_held_thrust_in_wind_respects_the_limiter():
    v = load_vehicle("dragon_l")
    t = wind_trim(v, 15.0)
    import math
    tilt = math.radians(t.tilt_deg)
    held = available_thrust(v, 15.0 * math.cos(tilt), 15.0 * math.sin(tilt))
    assert held < full_throttle(v).thrust_n          # wind costs thrust
    assert t.thrust_n / held == pytest.approx(t.thrust_fraction, rel=1e-9)


@pytest.mark.parametrize("name", VEHICLES)
def test_thin_air_costs_power_and_thrust(name):
    v = load_vehicle(name)
    sea, high = hover(v), hover(v, air_density(3000))
    assert high.power_w > sea.power_w
    assert high.thrust_to_weight < sea.thrust_to_weight
    assert high.endurance_min < sea.endurance_min


@pytest.mark.parametrize("name", VEHICLES)
def test_max_wind_is_the_feasibility_boundary(name):
    v = load_vehicle(name)
    m = max_wind(v)
    assert m["hold"] > 0
    assert wind_trim(v, m["hold"] - 0.3).feasible
    assert not wind_trim(v, m["hold"] + 0.3).feasible


@pytest.mark.parametrize("name", VEHICLES)
def test_max_wind_is_finite_and_positive_in_thin_air(name):
    v = load_vehicle(name)
    for alt in (0, 2000, 4000):
        m = max_wind(v, air_density(alt))
        assert 1.0 < m["hold"] < 60.0, (alt, m)
