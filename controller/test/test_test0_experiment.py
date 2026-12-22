"""Checks for the standalone simulator; no ROS or vehicle required."""
import os
from pathlib import Path
import unittest

from run_c2fix_test0_baseline import run


class TestTest0Experiment(unittest.TestCase):
    def test_invalid_parameters(self):
        for options in ({"rate": 30}, {"horizon": 1}, {"prediction_s": 0.02},
                        {"grid_power": 4}, {"measured_laps": 0}, {"seed": -1},
                        {"max_time_s": float("nan")}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                run(**options)

    def test_custom_grid_and_timeout_are_reported_without_config_changes(self):
        config = Path(__file__).resolve().parents[2] / "stack_master/config/mpc.yaml"
        before = config.read_bytes()
        home = os.environ.get("HOME")
        report = run(rate=75, horizon=20, prediction_s=1.2, measured_laps=1,
                     max_time_s=0.03)
        self.assertFalse(report["completed"])
        self.assertEqual(report["laps_done_including_warmup"], 0)
        c = report["conditions"]
        self.assertEqual(c["control_hz"], 75)
        self.assertEqual(c["horizon"], 20)
        self.assertAlmostEqual(1/75 + 19*c["preview_dt_s"], 1.2)
        self.assertAlmostEqual(c["mpc_deadline_ms"], 1000/75)
        self.assertAlmostEqual(c["osqp_limit_ms"], 10)
        self.assertEqual(config.read_bytes(), before)
        self.assertEqual(os.environ.get("HOME"), home)


if __name__ == "__main__":
    unittest.main()
