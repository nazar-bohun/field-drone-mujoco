import math

import pytest

from models import h2sim


@pytest.fixture(scope="module")
def flights():
    args = dict(h2_g=4.0, wind=8.0, planner="safe", seed=1)
    return {time: h2sim.run(**args, fc_fault_at_s=time) for time in (5.0, 100.0)}


def test_unannounced_failure_outbound_and_on_return(flights):
    early, late = flights[5.0], flights[100.0]
    a, b = early["metrics"], late["metrics"]
    assert a["decision"] == b["decision"] == "GO"
    assert a["planned_need_g"] == b["planned_need_g"] == 3.647
    assert a["fc_fault_phase"] == "out" and b["fc_fault_phase"] == "back"
    assert a["sampled"] and b["sampled"]

    assert not early["passed"] and a["crashed"] and not a["landed_on_pad"]
    assert a["min_battery_soc"] == 0
    assert math.hypot(*a["final_xyz"][:2]) == pytest.approx(162.32, abs=0.1)
    assert "crashed with" in early["summary"]
    assert a["h2_end_g"] == pytest.approx(3.9694, abs=0.001)

    assert late["passed"] and b["landed_on_pad"] and not b["crashed"]
    assert b["min_battery_soc"] == pytest.approx(0.364, abs=0.001)
    assert math.hypot(*b["final_xyz"][:2]) < 0.6
    assert b["h2_end_g"] == pytest.approx(3.0038, abs=0.001)


def test_stack_shutdown_is_immediate_and_permanent(flights):
    for time, flight in flights.items():
        metrics = flight["metrics"]
        before = [row for row in flight["trace"] if row["t"] < time]
        after = [row for row in flight["trace"] if row["t"] >= time]
        assert before[-1]["fc_w"] > 0
        assert metrics["fc_fault_triggered_at_s"] == time == after[0]["t"]
        assert all(row["fc_w"] == 0 for row in after)
        assert all(row["h2_g"] == metrics["fc_fault_h2_g"] for row in after)
        assert metrics["h2_end_g"] == metrics["fc_fault_h2_g"]


def test_sixty_second_fault_crashes_before_return():
    result = h2sim.run(4.0, 8.0, fc_fault_at_s=60)
    assert result["metrics"]["fc_fault_triggered_at_s"] == 60
    assert result["metrics"]["crashed"] and not result["metrics"]["landed_on_pad"]
    assert not result["passed"]


def test_first_physics_step_at_or_after_threshold():
    result = h2sim.fly(4.0, 0, post_x=3.0, keep_trace=False, fc_fault_at_s=0.015)
    assert result["fc_fault_triggered_at_s"] == 0.02
    assert result["fc_fault_phase"] == "climb"


@pytest.mark.parametrize("value", [True, "6", -0.01, float("nan"), float("inf"), float("-inf")])
def test_invalid_fault_time_rejected_before_planning(value):
    with pytest.raises(ValueError, match="fc_fault_at_s"):
        h2sim.run(fc_fault_at_s=value)


def test_unreached_cutoff_leaves_original_result_intact():
    basic = h2sim.run()
    assert basic["passed"] and basic["metrics"]["h2_end_g"] == pytest.approx(2.0125, abs=0.001)
    future = h2sim.run(fc_fault_at_s=1000)
    meta = future["metrics"]
    assert meta["fc_fault_triggered"] is False and meta["fc_fault_phase"] is None
    for key in tuple(meta):
        if key.startswith("fc_fault_"):
            meta.pop(key)
    assert future == basic


def test_hold_does_not_trigger_cutoff():
    result = h2sim.run(0.1, fc_fault_at_s=0)
    assert result["passed"] and result["metrics"]["decision"] == "HOLD"
    assert result["metrics"]["fc_fault_triggered"] is False
    assert result["metrics"]["h2_end_g"] == 0.1
