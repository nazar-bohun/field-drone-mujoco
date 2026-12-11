"""Offline force-response, reserves, and conservation tests for the shared mission."""
from dataclasses import replace

import pytest

from tools.native_flight.common import Flight, GRAVITY, Profile, State, bus_power
from tools.native_flight.mujoco_flight import MuJoCoFlight, run


@pytest.fixture
def aircraft():
    # The independent native backend uses a fixed efficiency for energy-accounting tests.
    return Profile(name="IE-SOAR-class geometry, fixed-efficiency regression",
                   dry_mass_kg=5.125, full_h2_g=.85, h2_reserve_g=.30, inaccessible_h2_g=.2097,
                   rotor_radius_m=.279, arm_offset_m=.283, rotor_thrust_limit_n=32.,
                   figure_of_merit=.65, drive_efficiency=.85, stack_net_w=800., net_efficiency=.479,
                   battery_wh=14.43, battery_start_soc=.90, battery_min_soc=.05,
                   battery_discharge_limit_w=1000., battery_charge_limit_w=100.)


def test_hover_scale_and_contact_to_contact_energy_balance(aircraft):
    assert bus_power(aircraft, aircraft.dry_mass_kg * GRAVITY / 4) == pytest.approx(436.792, abs=.002)
    r = run(aircraft)
    assert r["completed"] and r["end_reason"] == "landed" and r["landing_trigger"] == "hydrogen reserve"
    assert 0 < r["liftoff_s"] < r["on_station_s"] < r["start_descent_s"] < r["touchdown_s"]
    assert r["airborne_s"] == pytest.approx(r["touchdown_s"] - r["liftoff_s"])
    assert abs(r["landing_vertical_velocity_m_s"]) < 1 and r["horizontal_pad_error_m"] < .6
    assert aircraft.full_h2_g > r["tank_remaining_g"] >= aircraft.inaccessible_h2_g + aircraft.h2_reserve_g
    assert (r["takeoff_mass_kg"] - r["final_mass_kg"]) * 1000 == pytest.approx(r["h2_used_g"])
    e = r["energy_wh"]
    assert e["stack"] == pytest.approx(r["h2_used_g"] * 33.33 * aircraft.net_efficiency)
    assert e["stack"] + e["battery_discharged"] == pytest.approx(e["bus"] + e["battery_charged"] + e["spilled"])
    assert r["trace"][-1]["contact"] and r["native_steps"] == round(r["time_s"] / r["dt_s"])


def test_battery_limited_stack_returns_with_gas_still_loaded(aircraft):
    p = replace(aircraft, stack_net_w=280., full_h2_g=20., battery_wh=12., battery_start_soc=.8,
                battery_min_soc=.3, battery_discharge_efficiency=.93, battery_charge_efficiency=.9)
    r = run(p)
    assert r["completed"] and r["landing_trigger"] == "battery reserve"
    assert p.battery_min_soc <= r["minimum_battery_soc"] < p.battery_start_soc
    assert r["tank_remaining_g"] > 15
    e = r["energy_wh"]
    battery_net_wh = e["battery_discharged"] / .93 - e["battery_charged"] * .9
    assert battery_net_wh == pytest.approx(p.battery_wh * (p.battery_start_soc - r["final_battery_soc"]))


def test_discharge_power_cap_limits_actual_thrust(aircraft):
    p = replace(aircraft, stack_net_w=0, full_h2_g=0, inaccessible_h2_g=0, h2_reserve_g=0,
                battery_discharge_limit_w=210)
    f = Flight(p)
    cmd = f.command(State(0, 0, True))
    assert 0 < sum(cmd.rotor_forces_n) < GRAVITY * p.takeoff_mass_kg
    assert f.last_powers[0] <= 210
    r = run(p)
    assert not r["completed"] and r["liftoff_s"] is None and r["end_reason"] == "failed to take off"


def test_individual_actuators_apply_torque_to_unconstrained_body(aircraft):
    world = MuJoCoFlight(aircraft)
    world.data.qpos[2] += 1.0
    world.step((10., 0., 0., 0.), aircraft.takeoff_mass_kg)
    assert abs(world.data.qvel[3]) > .01 and abs(world.data.qvel[4]) > .01


def test_invalid_geometry_and_tank_inventory(aircraft):
    with pytest.raises(ValueError, match="overlap"):
        replace(aircraft, arm_offset_m=.1)
    with pytest.raises(ValueError, match="exceeds"):
        replace(aircraft, inaccessible_h2_g=aircraft.full_h2_g)
