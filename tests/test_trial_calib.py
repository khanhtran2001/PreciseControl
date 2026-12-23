"""The calibration screen on a simulated arm: the direction check finds the wiring faults."""
import unittest

import numpy as np

from precisecontrol.arm.direction_check import judge
from precisecontrol.trial_calib import TrialCalib

from .helpers import needs_model

BASE = np.full(6, 2000.0)


def moved(**counts):
    c = BASE.copy()
    for k, d in counts.items():
        c[int(k[1]) - 1] += d
    return c


class TestJudge(unittest.TestCase):
    def test_sign_follows_the_counts(self):
        self.assertEqual(judge(BASE, moved(m2=250), 1).sign, 1)
        self.assertEqual(judge(BASE, moved(m2=-250), 1).sign, -1)

    def test_small_move_is_rejected(self):
        self.assertFalse(judge(BASE, moved(m2=50), 1).ok)

    def test_wrong_motor_is_named(self):
        v = judge(BASE, moved(m3=250), 1)
        self.assertFalse(v.ok)
        self.assertIn("motor 3", v.text)

    def test_second_motor_moving_is_rejected(self):
        self.assertFalse(judge(BASE, moved(m2=250, m4=60), 1).ok)


@needs_model
class TestTrialCalib(unittest.TestCase):
    def walk(self, app):
        """Do every step the way a careful person would; stop at the first refusal."""
        for i in range(5):
            app.on_request({"kind": "start"})
            app.on_request({"kind": "hand", "args": {"joint": i, "deg": 25}})
            app.on_request({"kind": "check"})
            if app.step != i + 1:
                return i
        return 5

    def test_reversed_motor_is_found_and_then_the_twin_matches(self):
        app = TrialCalib(fault="reversed")
        app.on_request({"kind": "hand", "args": {"joint": 2, "deg": 25}})
        self.assertFalse(app.snapshot()["match"])
        app.restart("reversed")
        self.assertEqual(self.walk(app), 5)
        self.assertEqual(app.signs, [1, 1, -1, 1, 1])
        self.assertTrue(app.snapshot()["match"])

    def test_swapped_motors_stop_the_check(self):
        app = TrialCalib(fault="swapped")
        self.assertEqual(self.walk(app), 1)
        self.assertIn("swapped", app.message)

    def test_bad_requests_are_refused(self):
        app = TrialCalib()
        for m in ({"kind": "x"}, {"kind": "hand", "args": {"joint": 9, "deg": 1}}, {"kind": "restart", "args": {}}):
            self.assertFalse(app.on_request(m)["ok"])
