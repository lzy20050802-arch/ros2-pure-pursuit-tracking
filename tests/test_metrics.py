import sys
from math import sqrt
from pathlib import Path
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from benchmark import cases, score, select_baseline


class Metrics(TestCase):
    def test_design(self):
        train = list(cases("calibration", None))
        test = list(cases("test", 0.2))
        self.assertEqual(len(set(train)), 45)
        self.assertEqual(len(set(test)), 108)
        self.assertTrue(set(train).isdisjoint(test))
        self.assertEqual(len({t[:4] for t in test}), 36)

    def test_select_success_before_error(self):
        rows = [
            {"fixed_L": c[-1], "success": int(c[-1] != 0.2), "rmse": c[-1]}
            for c in cases("calibration", None)
        ]
        self.assertEqual(select_baseline(rows), 0.4)

    def test_scoring(self):
        stopped = {
            "arrived": 1,
            "s": 1.9,
            "cte": 0.03,
            "drift": 0.06,
            "odom_cte": 0,
            "goal_error": 0.07,
            "w": 0,
            "v": 0,
            "t": 1.5,
        }
        moving = dict(stopped, s=0, arrived=0, cte=0.04, w=1, v=0.3, t=0)
        result = score([moving] + [stopped] * 13)
        self.assertAlmostEqual(result["rmse"], sqrt(0.0025 / 2))
        self.assertEqual(result["after_1m"], 0.03)
        self.assertEqual(result["angular_tv"], 1)
        self.assertEqual(result["success"], 0)
        self.assertEqual(score([moving])["arrived"], 0)
        with self.assertRaises(ValueError):
            score([moving, stopped])
