import pytest

from models import h2sim as h


def test_fuel_cell_curve_is_physical():
    assert 0.6 < h.cell_voltage(0.5) < 0.8
    assert h.fc_gross_power(1.0) > h.FC_MAX_W
    # more power costs disproportionately more hydrogen (efficiency falls with load)
    assert h.h2_rate_g_s(800) / 800 > h.h2_rate_g_s(300) / 300


def test_fuel_cell_uses_rising_branch_through_rated_power():
    rated_gross_w = h.FC_MAX_W + h.FC_AUX_W
    current = h.fc_current_for(rated_gross_w)
    assert current <= h.I_PEAK
    assert h.fc_gross_power(current) == pytest.approx(rated_gross_w)

    rates = [h.h2_rate_g_s(watts) for watts in range(int(rated_gross_w) + 1)]
    assert all(lower < higher for lower, higher in zip(rates, rates[1:]))


def test_calm_mission_passes():
    o = h.run(3.0, 0, "safe")
    assert o["passed"] and o["metrics"]["decision"] == "GO" and o["metrics"]["sampled"]


def test_low_tank_holds():
    o = h.run(1.0, 0, "safe")
    assert o["passed"] and o["metrics"]["decision"] == "HOLD"


def test_naive_planner_in_wind_genuinely_fails():
    o = h.run(1.3, 8, "naive")
    assert o["metrics"]["decision"] == "GO" and not o["passed"]
    assert not o["checks"]["hydrogen_reserve_kept"]


def test_safe_planner_in_wind_holds():
    o = h.run(1.3, 8, "safe")
    assert o["passed"] and o["metrics"]["decision"] == "HOLD"


def test_wind_costs_more_hydrogen():
    calm = h.fly(1000, 0, keep_trace=False)["h2_used_g"]
    windy = h.fly(1000, 8, keep_trace=False)["h2_used_g"]
    assert windy > calm * 1.2
