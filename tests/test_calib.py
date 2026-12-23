import json
import os
import tempfile
import unittest

import numpy as np

from precisecontrol.arm.calib import GRIPPER_CLOSED, RANGE_MARGIN, TwinCalibration
from precisecontrol.config import JOINTS

# the real arm's LeRobot file (khanh_follower.json), copied so the tests don't need it
LEROBOT = {
    "shoulder_pan": {"id": 1, "range_min": 914, "range_max": 2919},
    "shoulder_lift": {"id": 2, "range_min": 715, "range_max": 3109},
    "elbow_flex": {"id": 3, "range_min": 1013, "range_max": 3209},
    "wrist_flex": {"id": 4, "range_min": 812, "range_max": 3141},
    "wrist_roll": {"id": 5, "range_min": 0, "range_max": 4095},
    "gripper": {"id": 6, "range_min": 1779, "range_max": 3251},
}


class TestTwinCalibration(unittest.TestCase):
    def setUp(self):
        self.cal = TwinCalibration.from_lerobot(LEROBOT)

    def test_round_trip_inside_range(self):
        lo, hi = self.cal.model_range()
        rng = np.random.default_rng(0)
        for _ in range(50):
            # stay clear of the margin so to_counts doesn't clip
            q = lo + 0.05 + rng.random(6) * (hi - lo - 0.1)
            np.testing.assert_allclose(self.cal.to_rad(self.cal.to_counts(q)), q, atol=1e-9)

    def test_convention_a_middle_is_zero(self):
        mid = np.array([(LEROBOT[j]["range_min"] + LEROBOT[j]["range_max"]) / 2 for j in JOINTS])
        q = self.cal.to_rad(mid)
        np.testing.assert_allclose(q[:5], 0, atol=1e-12)

    def test_convention_b_zero_is_2047(self):
        cal = TwinCalibration.from_lerobot(LEROBOT, convention="B")
        np.testing.assert_allclose(cal.to_rad(np.full(6, 2047.0))[:5], 0)
        with self.assertRaises(ValueError):
            TwinCalibration.from_lerobot(LEROBOT, convention="C")

    def test_one_count_is_2pi_over_4096(self):
        c = self.cal.zero.copy()
        dq = self.cal.to_rad(c + 1) - self.cal.to_rad(c)
        np.testing.assert_allclose(dq, 2 * np.pi / 4096)

    def test_sign_minus_one_mirrors(self):
        flipped = self.cal.copy()
        flipped.sign[1] = -1
        c = self.cal.zero + 100
        self.assertAlmostEqual(flipped.to_rad(c)[1], -self.cal.to_rad(c)[1])
        self.assertAlmostEqual(flipped.to_rad(c)[0], self.cal.to_rad(c)[0])
        lo, hi = flipped.model_range()
        self.assertTrue(np.all(lo < hi))

    def test_gripper_closed_at_range_min(self):
        g = JOINTS.index("gripper")
        c = self.cal.zero.copy()
        c[g] = LEROBOT["gripper"]["range_min"]
        self.assertAlmostEqual(self.cal.to_rad(c)[g], GRIPPER_CLOSED)
        self.assertAlmostEqual(self.cal.model_range()[0][g], GRIPPER_CLOSED)

    def test_to_counts_never_leaves_range(self):
        for q in (np.full(6, -100.0), np.full(6, 100.0), np.zeros(6)):
            c = self.cal.to_counts(q)
            self.assertTrue(np.all(c >= self.cal.range_min + RANGE_MARGIN))
            self.assertTrue(np.all(c <= self.cal.range_max - RANGE_MARGIN))

    def test_save_load_round_trip(self):
        cal = self.cal.copy()
        cal.sign[2] = -1
        cal.zero[3] += 37
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "sub", "twin.json")
            cal.save(path, notes={"who": "test"})
            with open(path) as f:
                raw = json.load(f)
            self.assertIn("rule", raw)
            self.assertIn("date", raw)
            self.assertEqual(raw["notes"], {"who": "test"})
            self.assertEqual(raw["joints"]["elbow_flex"]["sign"], -1)
            back = TwinCalibration.load(twin_path=path, lerobot_path="/nonexistent")
            for k in ("zero", "sign", "offset", "range_min", "range_max"):
                np.testing.assert_allclose(getattr(back, k), getattr(cal, k))
            self.assertIn("twin check", back.source)

    def test_load_falls_back_to_lerobot(self):
        with tempfile.TemporaryDirectory() as d:
            lr = os.path.join(d, "lerobot.json")
            with open(lr, "w") as f:
                json.dump(LEROBOT, f)
            twin = os.path.join(d, "missing.json")
            cal = TwinCalibration.load(twin_path=twin, lerobot_path=lr)
            self.assertIn("LeRobot", cal.source)
            np.testing.assert_allclose(cal.zero, self.cal.zero)
            # a saved file is preferred, unless ignore_saved
            cal2 = cal.copy()
            cal2.zero[0] += 10
            cal2.save(twin)
            self.assertIn("twin check", TwinCalibration.load(twin, lr).source)
            self.assertIn("LeRobot", TwinCalibration.load(twin, lr, ignore_saved=True).source)
            with self.assertRaises(FileNotFoundError):
                TwinCalibration.load(twin, os.path.join(d, "nope.json"), ignore_saved=True)

    def test_bad_values_rejected(self):
        with self.assertRaises(ValueError):
            TwinCalibration(np.zeros(6), [1, 1, 1, 1, 1, 0], np.zeros(6), np.zeros(6), np.full(6, 100))
        with self.assertRaises(ValueError):
            TwinCalibration(np.zeros(5), np.ones(5), np.zeros(5), np.zeros(5), np.full(5, 100))


if __name__ == "__main__":
    unittest.main()
