import unittest
from src.energy import HOURS, Store, compare_equal_mass, run_week, week_checkpoints


class TestEnergy(unittest.TestCase):
    def test_zero_sun_reference_values(self):
        cases = week_checkpoints()
        for wh, hours in (("416", 168), ("400", 160)):
            self.assertEqual(cases[wh]["recording_hours"], hours)
            self.assertEqual(cases[wh]["final_wh"], 20)
            self.assertTrue(cases[wh]["returned_with_reserve"])

    def test_hourly_sunlight_can_extend_coverage(self):
        pack = Store(400, 0, 400, 120, 0, 10)
        result = run_week(pack, [2] * 8 + [0] * 160)
        self.assertEqual(result["recording_hours"], 168)
        self.assertEqual(result["final_wh"], 20)

    def test_late_sun_cannot_revive_departed_mission(self):
        pack = Store(82, 0, 82, 120, 0, 10)
        result = run_week(pack, [0, 0] + [20] * 166)
        self.assertEqual(result["recording_hours"], 1)
        self.assertEqual(result["final_wh"], 20)

    def test_stack_and_buffer_limits_apply_to_return_and_capture(self):
        weak = Store(400, 200, 400, 90, 20, 10)
        r = run_week(weak)
        self.assertFalse(r["returned_with_reserve"])
        self.assertIsNone(r["final_wh"])
        self.assertEqual(r["recording_hours"], 0)
        # After one recording hour the battery can cover its half of return,
        # but a second hour consumes too much buffer despite ample total Wh.
        tiny_buffer = Store(32, 500, 32, 60, 60, 10)
        r = run_week(tiny_buffer, recorder_w=62)
        self.assertEqual(r["recording_hours"], 1)
        self.assertTrue(r["returned_with_reserve"])

    def test_hourly_storage_balance_with_saturation_and_power_limits(self):
        start = Store(5, 5, 10, 2, 2, 1)
        charged = start.supply(2, solar_w=12)
        self.assertEqual((charged.battery_wh, charged.cell_wh), (6, 5))
        self.assertEqual(charged.supply(3).battery_wh, 5)
        self.assertEqual(charged.supply(3).cell_wh, 3)
        self.assertIsNone(start.supply(5))
        self.assertEqual(start.supply(0, hours=10, solar_w=10).battery_wh, 10)

    def test_equal_mass_comparison_before_outbound(self):
        r = compare_equal_mass()
        for name in ("battery", "hybrid"):
            entry = r[name]
            self.assertAlmostEqual(sum(entry["masses"].values()), 2)
            initial = entry["initial_store"]
            self.assertAlmostEqual(initial["battery_wh"] + initial["cell_wh"]
                                   - entry["at_site_wh"], 60)
            self.assertTrue(entry["week"]["returned_with_reserve"])
        self.assertEqual(r["battery"]["week"]["recording_hours"], 160)
        self.assertEqual(r["hybrid"]["week"]["recording_hours"], 168)
        self.assertEqual(r["extra_observation_hours"], 8)
        sunny = compare_equal_mass([2.0] * HOURS)
        self.assertEqual(sunny["extra_observation_hours"], 0)

    def test_invalid_energy_and_solar_values(self):
        with self.assertRaises(ValueError):
            Store(2, 0, 1, 1, 0, 1)
        with self.assertRaises(ValueError):
            Store(float("nan"), 0, 1, 1, 0, 1)
        pack = Store(2, 0, 2, 1, 0, 1)
        for profile in ([-1] * HOURS, [1] * 167, [float("nan")] * HOURS):
            with self.assertRaises(ValueError):
                run_week(pack, profile)
