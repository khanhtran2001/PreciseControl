"""The live screen trial: what the page is told about the arm, and that a block becomes visible."""
import unittest

import numpy as np

from precisecontrol.trial_live import TrialLive
from precisecontrol.ui.dashboard import Dashboard

from .helpers import needs_model, pad

DT = 0.01


@needs_model
class TestTrialLive(unittest.TestCase):
    def setUp(self):
        self.pad = pad()
        self.pad.connected = False
        self.app = TrialLive(pad=type("P", (), {"read": lambda _: self.pad})())
        self.app.geoms = Dashboard(self.app).geoms

    def run_for(self, seconds):
        for _ in range(round(seconds / DT)):
            self.app.tick(DT)

    def ask(self, kind, times=1, **args):
        for _ in range(times):
            self.assertTrue(self.app.on_request({"kind": kind, "args": args})["ok"])
            self.run_for(DT)

    def live(self):
        return self.app.snapshot()["live"]

    def test_the_selected_joint_names_the_part_that_turns(self):
        self.ask("select_joint", to=2)
        self.assertEqual(self.live()["joint"]["body"], "lower_arm")
        self.assertAlmostEqual(np.linalg.norm(self.live()["joint"]["axis"]), 1)
        self.ask("set_coord", to="WORLD")
        self.assertIsNone(self.live()["joint"])

    def test_normal_moves_are_not_reported_as_blocked(self):
        self.ask("set_override", to="100%")
        for axis in ("J1", "J2", "J3", "J4", "J5"):
            self.ask("jog", times=5, axis=axis, value=1)
            self.run_for(1.0)
            self.assertEqual(self.live()["status"], "READY")

    def test_a_blocked_arm_is_reported_and_recovers(self):
        self.ask("set_override", to="50%")
        self.ask("sim_block")
        self.ask("jog", times=5, axis="J3", value=1)
        self.run_for(1.0)
        live = self.live()
        self.assertEqual(live["status"], "NOT FOLLOWING")
        self.assertIn("J3", live["text"])
        self.assertAlmostEqual(live["gap"]["deg"], 10, delta=1)
        self.assertEqual(len(live["ghost"]), len(self.app.geoms))
        self.ask("sim_block")
        self.run_for(2.0)
        self.assertEqual(self.live()["status"], "READY")

    def test_moved_counts_from_zero(self):
        self.ask("set_coord", to="WORLD")
        self.run_for(1.0)
        self.ask("zero")
        self.ask("jog", times=5, axis="Z", value=-1)      # 5 steps of 1 mm
        self.run_for(1.5)
        m = self.live()["moved"]
        np.testing.assert_allclose([m["x"], m["y"], m["z"]], [0, 0, -5], atol=0.3)

    def test_status_says_why_the_arm_will_not_move(self):
        self.ask("position_lock", on=True)
        self.assertEqual(self.live()["status"], "HOLD")
        self.ask("jog", axis="J1", value=1)
        self.assertEqual(self.live()["status"], "REFUSED")
        self.ask("estop")
        self.assertEqual(self.live()["status"], "E-STOP")

    def test_pad_without_r1_is_idle(self):
        self.pad.connected = True
        self.run_for(DT)
        self.assertEqual(self.live()["status"], "IDLE")


if __name__ == "__main__":
    unittest.main()
