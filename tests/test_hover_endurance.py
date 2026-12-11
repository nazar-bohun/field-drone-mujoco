import pytest

from tools.hover_endurance import hover_trial


def test_short_hover_reports_no_fuel_events():
    result = hover_trial(3, 1)
    assert result["end_reason"] == "time limit"
    assert result["aircraft_mass_kg"] == pytest.approx(5.125)
    assert result["start_battery_wh"] == pytest.approx(0.9 * 14.43)
    assert result["first_observed_at_or_below_h2_reserve_s"] is None
    assert result["hydrogen_depleted_s"] is None


def test_calm_hover_keeps_hydrogen_reserve_and_battery_endpoints_separate():
    result = hover_trial(3, 600)
    reserve = result["first_observed_at_or_below_h2_reserve_s"]
    empty = result["hydrogen_depleted_s"]
    battery_floor = result["first_observed_at_or_below_five_percent_battery_s"]
    assert reserve == pytest.approx(325.2, abs=0.2)
    assert empty == pytest.approx(364.42, abs=0.02)
    assert reserve < empty < battery_floor < result["stop_s"]
    assert result["trace"][-1]["h2_g"] == pytest.approx(0.2097, abs=0.0001)
    assert result["crashed"]
    assert result["end_reason"] == "simulated ground impact"
