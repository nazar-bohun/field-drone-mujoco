"""Power and hydrogen accounting in the private endurance study model."""
import importlib.util
import math

import pytest

from models import h2sim as judged
from tools.endurance_fuel_cell import install


@pytest.fixture
def model():
    spec = importlib.util.spec_from_file_location("models.endurance_model_for_test", judged.__file__)
    private = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(private)
    judged_rate = judged.h2_rate_g_s
    original_private_rate = private.h2_rate_g_s
    details = install(private)
    assert private.h2_rate_g_s is not original_private_rate
    assert judged.h2_rate_g_s is judged_rate
    return private, details


def test_rated_stack_power_and_hydrogen_flow(model):
    engine, details = model
    stack = engine.h2power
    point = stack.operating_point(engine.FC_MAX_W)
    assert point["i_ma_cm2"] == pytest.approx(475.2564, abs=.0001)
    assert stack.gross_power(point["i_ma_cm2"]) == pytest.approx((800 / .95 + 20) / .97, abs=1e-8)
    assert point["i_ma_cm2"] < details["peak_current_density_ma_cm2"] == 948
    assert details["peak_gross_w"] == pytest.approx(1463.945, abs=.001)
    expected_flow = 48 * (60 * point["i_ma_cm2"] / 1000) * 2.01588 / (2 * 96485.33212 * .97)
    assert engine.h2_rate_g_s(800) == pytest.approx(expected_flow)
    assert engine.h2_rate_g_s(0) == 0


def test_forward_power_across_auxiliary_load_hover_and_peak(model):
    engine, details = model
    stack = engine.h2power
    peak = details["peak_gross_w"]
    requests = [0, 1e-12, 1, 19.99, 20, 20.01, 30, 400, 511.12, 800, peak - 1e-6, peak]
    currents = [stack.current_for_gross(watts) for watts in requests]
    assert currents == sorted(currents)
    assert currents[0] == pytest.approx(0, abs=1e-11)
    for watts, milliamps_per_cm2 in zip(requests, currents):
        assert stack.gross_power(milliamps_per_cm2) == pytest.approx(watts, abs=1e-8, rel=0)

    for net_w in (1e-12, 1, 30, 400, 511.12, 799.999, 800):
        point = stack.operating_point(net_w)
        assert stack.net_from_gross(stack.gross_power(point["i_ma_cm2"])) == pytest.approx(net_w, abs=1e-8, rel=0)
        assert engine.h2_rate_g_s(net_w) == point["h2_g_s"]


def test_reject_unavailable_or_invalid_power(model):
    engine, details = model
    above_gross_peak = engine.h2power.net_from_gross(details["peak_gross_w"] + 1e-9)
    for watts in (-.1, math.inf, -math.inf, math.nan, engine.FC_MAX_W + 1e-9, above_gross_peak):
        with pytest.raises(ValueError, match="Net stack request"):
            engine.h2_rate_g_s(watts)
