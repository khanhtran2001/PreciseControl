"""The command layer on the simulated arm: screen and pad -> commands -> modes -> target."""
import unittest

import numpy as np

from precisecontrol.trial_jog import TrialJog

from .helpers import needs_model, pad

DT = 0.01


@needs_model
class TestTrialJog(unittest.TestCase):
    def setUp(self):
        self.pad = pad()
        self.app = TrialJog(pad=type("P", (), {"read": lambda _: self.pad})())
        self.jog = self.app.state.jog

    def run_for(self, seconds=DT, **state):
        self.pad = pad(**state)
        for _ in range(round(seconds / DT)):
            self.app.tick(DT)

    def ask(self, kind, **args):
        self.assertTrue(self.app.on_request({"kind": kind, "args": args})["ok"])
        self.run_for()
        return self.app.state.refused

    def target(self):
        return self.app.core.q_target.copy()

    def tcp(self):
        return self.app.kin.pose(self.app.core.q_target)

    def test_screen_step_moves_one_joint_by_one_step(self):
        q0 = self.target()
        self.assertEqual(self.ask("jog", axis="J2", value=1), "")
        np.testing.assert_allclose(np.rad2deg(self.target() - q0), [0, 0.5, 0, 0, 0, 0], atol=1e-9)

    def test_page_cannot_ask_for_a_big_or_held_move(self):
        q0 = self.target()
        self.ask("jog", axis="J2", value=1000, how="speed")
        self.assertAlmostEqual(np.rad2deg(self.target() - q0)[1], 0.5)
        self.assertFalse(self.app.on_request({"kind": "deadman", "args": {"on": True}})["ok"])
        self.assertFalse(self.app.on_request({"kind": "jog", "args": {"axis": "J2", "value": "x"}})["ok"])

    def test_world_step_is_straight_and_locks_hold(self):
        self.ask("set_coord", to="WORLD")
        p0 = self.tcp()
        for _ in range(10):
            self.assertEqual(self.ask("jog", axis="Z", value=-1), "")
        np.testing.assert_allclose((self.tcp() - p0)[:3] * 1000, [0, 0, -10], atol=0.05)
        self.ask("set_lock", to="Z ONLY")
        p1 = self.tcp()
        self.assertIn("locked", self.ask("jog", axis="X", value=1))
        np.testing.assert_array_equal(self.tcp(), p1)

    def test_out_of_reach_is_refused_and_does_not_drift(self):
        self.ask("set_coord", to="WORLD")
        self.ask("set_override", to="100%")
        why = ""
        for _ in range(60):
            p = self.tcp()
            why = self.ask("jog", axis="X", value=1)
            if why:
                break
        self.assertIn("out of reach", why)
        np.testing.assert_array_equal(self.tcp(), p)

    def test_pad_needs_r1(self):
        q0 = self.target()
        self.run_for(0.5, ly=1.0)
        np.testing.assert_array_equal(self.target(), q0)
        self.run_for(0.5, ly=1.0, rb=True)
        self.assertGreater(self.target()[1], q0[1] + 0.02)

    def test_switching_joint_waits_for_the_stick_to_centre(self):
        self.run_for(ly=1.0)
        self.run_for(ly=1.0, right=True)               # J2 -> J3 with the stick pushed
        q0 = self.target()
        self.run_for(0.3, ly=1.0, rb=True)
        np.testing.assert_array_equal(self.target(), q0)
        self.run_for(0.05, rb=True)                    # centre, then push again
        self.run_for(0.3, ly=1.0, rb=True)
        self.assertGreater(self.target()[2], q0[2])
        self.assertEqual(self.target()[1], q0[1])

    def test_no_mode_change_while_jogging(self):
        self.run_for(0.1, ly=1.0, rb=True)
        self.app.on_request({"kind": "set_coord", "args": {"to": "WORLD"}})
        self.run_for(ly=1.0, rb=True)
        self.assertEqual(self.jog.coord, "JOINT")

    def test_estop_blocks_everything_until_cleared(self):
        self.ask("estop")
        q0 = self.target()
        self.run_for(1.0)
        np.testing.assert_array_equal(self.target(), q0)   # holds, does not sag
        self.assertIn("E-STOP", self.ask("jog", axis="J1", value=1))
        self.ask("clear_estop")
        self.assertEqual(self.ask("jog", axis="J1", value=1), "")

    def test_position_lock_leaves_the_gripper_free(self):
        self.ask("position_lock", on=True)
        self.assertIn("position lock", self.ask("jog", axis="J1", value=1))
        g = self.target()[5]
        self.assertEqual(self.ask("gripper", value=1), "")
        self.assertGreater(self.target()[5], g)

    def test_unbuilt_modes_say_so(self):
        self.assertIn("not built", self.ask("set_coord", to="TOOL"))

    def test_fine_level_moves_one_step_per_flick(self):
        self.ask("set_override", to="FINE")
        self.run_for(0.05, rb=True)
        q0 = self.target()
        self.run_for(0.3, ly=1.0, rb=True)
        self.assertAlmostEqual(np.rad2deg(self.target() - q0)[1], 0.25)
