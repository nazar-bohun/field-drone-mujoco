import pytest

from models import h2power as power


def test_400_w_operating_point_and_datasheet_endurance():
    point = power.operating_point(400)
    assert point["v_cell"] == pytest.approx(0.703, abs=0.001)
    assert point["i_stack_a"] == pytest.approx(13.48, abs=0.01)
    assert point["eff_lhv"] == pytest.approx(0.479, abs=0.001)
    flow_g_per_h = power.h2_rate_g_s(400) * 3600
    assert flow_g_per_h == pytest.approx(25.1, abs=0.2)
    # kg/m³ is numerically equal to g/L. The datasheet comparison uses total fill.
    cylinder_g = 9.0 * power.h2_density(350)
    assert cylinder_g == pytest.approx(220, abs=1)
    assert cylinder_g / flow_g_per_h == pytest.approx(8.8, abs=0.1)


def test_tank_pressure_and_unusable_fuel():
    assert power.tank_pressure_bar(3.0) == pytest.approx(74.4, abs=0.1)
    assert power.UNUSABLE_G == pytest.approx(0.210, abs=0.001)
    assert power.tank_pressure_bar(power.UNUSABLE_G) == pytest.approx(5.0)


def test_fuel_cell_curve_is_physical():
    assert 0.6 < power.cell_voltage_ma(500) < 0.8
    assert power.gross_power(1000) > power.P_NET_MAX
    assert power.h2_rate_g_s(800) / 800 > power.h2_rate_g_s(300) / 300


def test_solver_stays_on_rising_branch_through_rated_power():
    assert power.P_NET_MAX == 800
    previous_current = previous_flow = 0.0
    assert power.h2_rate_g_s(0) == 0
    for watts in range(1, 801):
        point = power.operating_point(watts)
        current = point["i_ma_cm2"]
        assert previous_current < current < power.I_PEAK_MA
        gross = power.gross_power(current)
        assert gross < power.gross_power(current + 0.01)
        assert gross == pytest.approx(point["p_gross_w"])
        assert power.net_from_gross(gross) == pytest.approx(watts)
        flow = power.h2_rate_g_s(watts)
        assert flow > previous_flow
        previous_current, previous_flow = current, flow
