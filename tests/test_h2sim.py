import pytest

from models import h2sim as h


def test_calm_mission_passes():
    o = h.run(3.0, 0, "safe")
    metrics = o["metrics"]
    assert o["passed"] and metrics["decision"] == "GO" and metrics["sampled"]
    assert (metrics["tank_start_bar"], metrics["tank_end_bar"]) == (74.4, 49.2)
    assert metrics["h2_usable_end_g"] == 1.8028
    assert metrics["sample_quality"] == "good"
    assert metrics["sample_temp_c"] == pytest.approx(18.5, abs=0.01)
    assert 0 < metrics["sample_temp_std_c"] < 0.2
    assert 0 <= metrics["sample_mean_offset_m"] < 0.5
    assert 0 <= metrics["sample_max_tilt_deg"] < 15


def test_low_tank_holds():
    o = h.run(1.0, 0, "safe")
    assert o["passed"] and o["metrics"]["decision"] == "HOLD"


def test_naive_planner_in_wind_genuinely_fails():
    o = h.run(1.6, 8, "naive")
    assert o["metrics"]["decision"] == "GO" and not o["passed"]
    assert not o["checks"]["hydrogen_reserve_kept"]
    assert o["metrics"]["h2_usable_end_g"] == 0
    assert o["metrics"]["tank_end_bar"] == 5.0


@pytest.mark.parametrize("fuel,planner,need", [(1.3, "naive", 1.497), (1.3, "safe", 3.647), (1.6, "safe", 3.647)])
def test_windy_mission_holds_when_planned_fuel_is_unavailable(fuel, planner, need):
    o = h.run(fuel, 8, planner)
    assert o["passed"] and o["metrics"]["decision"] == "HOLD"
    assert o["metrics"]["planned_need_g"] == need
    assert o["metrics"]["h2_end_g"] == fuel


def test_wind_costs_more_hydrogen():
    calm = h.fly(1000, 0, keep_trace=False)["h2_used_g"]
    windy = h.fly(1000, 8, keep_trace=False)["h2_used_g"]
    assert windy > calm * 1.2
