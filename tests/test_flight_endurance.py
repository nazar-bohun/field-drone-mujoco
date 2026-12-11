import json
import sys

import pytest

from tools.flight_endurance import forecast, main, private_model, run_trial, summarize


def test_dwell_changes_only_the_private_model():
    ordinary = private_model(15.0, 240.0)
    extended = private_model(120.0, 600.0)
    assert ordinary.fly.__globals__["SAMPLE_HOLD_S"] == 15.0
    assert ordinary.fly.__globals__["TIMEOUT_S"] == 240.0
    assert extended.fly.__globals__["SAMPLE_HOLD_S"] == 120.0
    assert extended.fly.__globals__["TIMEOUT_S"] == 600.0
    with pytest.raises(ValueError):
        private_model(float("nan"), 600)


def test_private_fuel_validation_uses_the_judges_physical_power_curve():
    judge = private_model(15, 240, "judge-baseline")
    original_flow = judge.h2_rate_g_s
    corrected = private_model(15, 240, "corrected")
    for requested_w in (400.0, 800.0):
        point = corrected.h2power.operating_point(requested_w)
        gross_w = corrected.h2power.gross_power(point["i_ma_cm2"])
        assert corrected.h2power.net_from_gross(gross_w) == pytest.approx(requested_w)
        assert corrected.h2_rate_g_s(requested_w) == pytest.approx(original_flow(requested_w))
    with pytest.raises(ValueError, match="Net stack request"):
        corrected.h2_rate_g_s(830.0)
    assert judge.h2_rate_g_s is original_flow


def test_ordinary_schedule_reproduces_native_flight_and_observes_touchdown():
    row = run_trial((3, 0, 1, 15))
    assert row["within_limits"] and all(row["checks"].values())
    assert row["h2_end_g"] == pytest.approx(2.0125, abs=0.0002)
    assert (row["tank_start_bar"], row["tank_end_bar"]) == (74.4, 49.2)
    assert row["sample_quality"] == "good" and row["sample_temp_c"] == pytest.approx(18.5)
    assert row["h2_exhausted_at_s"] is None
    assert row["ground_clear_on_first_step"]
    assert row["first_ground_contact_after_climb_s"] == pytest.approx(114.64, abs=0.03)
    assert row["first_ground_contact_after_climb_s"] <= row["model_stop_s"]


def test_one_custom_flight_reports_fuel_reserve_and_time(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["flight_endurance.py", "--h2", "1", "--dwell", "1"])
    main()
    row = json.loads(capsys.readouterr().out)
    assert row["fuel_model"] == "corrected" and row["verdict"] == "FAIL"
    assert row["h2_end_g"] == pytest.approx(0.2097, abs=0.0001)
    assert row["h2_usable_end_g"] == 0 < row["hydrogen_reserve_required_g"]
    assert row["aircraft_mass_kg"] == pytest.approx(5.125)
    assert row["landed_on_pad"] and row["first_ground_contact_after_climb_s"] > 90


def test_preflight_holds_for_missed_pad_even_when_fuel_is_sufficient(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["flight_endurance.py", "--preflight", "--h2", "4", "--wind", "8"])
    main()
    report = json.loads(capsys.readouterr().out)
    prediction = report["forecast"]
    assert prediction["decision"] == "HOLD"
    assert prediction["failure_reasons"] == ["collected_sample", "returned_to_pad"]
    assert prediction["required_h2_g"] == pytest.approx(3.647, abs=0.0005)
    assert prediction["forecast_final_pad_distance_m"] == pytest.approx(301.78, abs=0.01)
    assert prediction["forecast_time_limit_s"] == 240
    assert report["hypothetical_realized_flight"]["verdict"] == "PASS"


def test_preflight_compares_requested_tank_to_margin_and_reserve():
    low = forecast((1, 0, 1, 15), "corrected", 240)
    assert low["decision"] == "HOLD" and low["failure_reasons"] == ["available_fuel_covers_budget"]
    assert low["regulator_cutoff_g"] == pytest.approx(0.210, abs=0.0005)
    assert low["required_h2_g"] == pytest.approx(
        1.15 * low["forecast_consumption_g"] + 0.30 + low["regulator_cutoff_g"], abs=0.000005
    )
    assert low["required_h2_g"] == pytest.approx(1.645, abs=0.0005)


def test_long_dwell_extends_preflight_and_hypothetical_mission_clocks(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["flight_endurance.py", "--preflight", "--h2", "5", "--dwell", "250"])
    main()
    report = json.loads(capsys.readouterr().out)
    assert report["forecast"]["decision"] == "GO"
    assert report["hypothetical_realized_flight"]["verdict"] == "PASS"
    assert 240 < report["forecast"]["forecast_model_stop_s"] < report["time_limit_s"]


def test_summary_retains_failing_schedules_between_passing_ones():
    def row(dwell, passed):
        return {
            "h2_start_g": 3, "wind_m_s": 8, "gust_seed": 1,
            "requested_dwell_s": dwell, "within_limits": passed,
            "first_ground_contact_after_climb_s": 100 + dwell,
        }

    result, = summarize([row(45, True), row(30, False), row(15, True), row(60, False)])
    assert result["passing_dwell_seconds"] == [15, 45]
    assert result["longest_passing_tested_dwell_s"] == 45
    assert result["touchdown_at_longest_passing_tested_dwell_s"] == 145
    assert result["next_tested_failing_dwell_s"] == 60
    none, = summarize([row(15, False), row(1, False)])
    assert none["longest_passing_tested_dwell_s"] is None
    assert none["next_tested_failing_dwell_s"] == 1
