"""Independent checks for the optional force-driven environmental sampling flight."""
from dataclasses import replace
from pathlib import Path

import pytest

from tools.native_flight.common import Profile, State, bus_power, run_backend
from tools.native_flight.mujoco_flight import run
from tools.native_flight.sampling_flight import SamplingFlight, rotor_demand

PROFILE = Path(__file__).with_name("fixtures") / "native-sampling-profile.json"


def test_site_then_return_then_actual_touchdown():
    p = replace(Profile.load(PROFILE), mission_distance_m=20., full_h2_g=1.5)
    result = run(p)
    assert result["completed"] and result["reserve_met"]
    assert [event["phase"] for event in result["phase_events"]] == ["climb", "outbound", "on site", "return", "descend"]
    _, _, arrival, departure, descent = result["phase_events"]
    assert result["sample_observed_s"] >= arrival["t_s"] + 15 - 1e-9
    assert result["observed_on_site_s"] == pytest.approx(departure["t_s"] - arrival["t_s"])
    assert result["sample_xyz_m"] == pytest.approx((20., 0., 6.), abs=.01)
    assert descent["x_m"] < .3 and result["touchdown_s"] > descent["t_s"]
    assert result["trace"][-1]["contact"] and result["horizontal_pad_error_m"] < .6
    assert result["peak_rotor_thrust_spread_n"] > .1 and result["peak_tilt_deg"] > 5
    energy = result["energy_wh"]
    assert energy["bus"] + energy["battery_charged"] + energy["spilled"] == pytest.approx(
        energy["stack"] + energy["battery_discharged"])


def test_rotor_power_charges_differential_thrust_at_same_collective():
    p = Profile.load(PROFILE)
    even = rotor_demand(p, [7.5]*4, 0, 0)
    assert even == pytest.approx(bus_power(p, 7.5))
    assert rotor_demand(p, [5., 5., 10., 10.], 0, 0) > even
    assert rotor_demand(p, [7.5]*4, 0, 10) - even == pytest.approx(10/p.drive_efficiency)


def test_legacy_backend_cannot_synthesize_measured_attitude_or_flight():
    p = replace(Profile.load(PROFILE), mission_distance_m=300.)
    with pytest.raises(ValueError, match="world-frame drag"):
        run_backend(p, object())
    mission = SamplingFlight(p, 1/60)
    with pytest.raises(ValueError, match="measured attitude"):
        mission.act(State(0, 0, True))


def test_unexpected_contact_does_not_count_as_a_good_landing():
    p = replace(Profile.load(PROFILE), mission_distance_m=300.)
    mission = SamplingFlight(p, 1/60)
    mission.liftoff = .01
    mission.observe(State(.01, -1.4, True, 16., 0.))
    assert mission.report()["end_reason"] == "unexpected ground contact"
    assert not mission.report()["completed"]


def test_initial_reserve_hold_spends_no_fuel():
    p = replace(Profile.load(PROFILE), mission_distance_m=300., full_h2_g=.74)
    result = run(p)
    assert result["end_reason"] == "held on pad at initial reserve check"
    assert result["airborne_s"] is None and result["h2_used_g"] == 0 and result["native_steps"] == 0
