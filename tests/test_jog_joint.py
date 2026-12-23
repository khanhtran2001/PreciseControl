import unittest

import numpy as np

from precisecontrol.config import SPEEDS
from precisecontrol.inputs.gamepad import deadzone
from precisecontrol.today.jog import Jogger

from .helpers import pad

LO = np.full(6, -1.5)
HI = np.full(6, 1.5)


class TestJointJog(unittest.TestCase):
    def setUp(self):
        self.j = Jogger(LO, HI, np.zeros(6))

    def run_for(self, state, seconds, dt=0.01):
        for _ in range(int(round(seconds / dt))):
            q = self.j.update(state, dt)
        return q

    def test_nothing_moves_without_deadman(self):
        q = self.run_for(pad(ly=1.0), 1.0)
        np.testing.assert_allclose(q, 0)

    def test_jog_selected_joint_at_preset_speed(self):
        q = self.run_for(pad(ly=1.0, rb=True), 1.0)
        v = SPEEDS[self.j.speed]["joint"]
        self.assertAlmostEqual(q[1], v, places=6)
        np.testing.assert_allclose(np.delete(q, 1), 0)

    def test_deadzone_ignores_small_stick_noise(self):
        self.assertEqual(deadzone(0.05), 0.0)
        q = self.run_for(pad(ly=0.08, rb=True), 1.0)
        np.testing.assert_allclose(q, 0)

    def test_select_joint_with_dpad(self):
        self.j.update(pad(right=True), 0.01)
        self.j.update(pad(), 0.01)
        self.assertEqual(self.j.joint, 2)
        for _ in range(10):  # clamps at J5
            self.j.update(pad(right=True), 0.01)
            self.j.update(pad(), 0.01)
        self.assertEqual(self.j.joint, 4)

    def test_speed_cycle_and_ultra_fine_is_slow(self):
        while self.j.speed != 2:
            self.j.update(pad(lb=True), 0.01)
            self.j.update(pad(), 0.01)
        q = self.run_for(pad(ly=1.0, rb=True), 1.0)
        self.assertLess(abs(q[1]), np.deg2rad(2))

    def test_position_lock_freezes_arm_but_not_gripper(self):
        self.j.update(pad(b=True), 0.01)
        q = self.run_for(pad(ly=1.0, rt=1.0, rb=True), 0.5)
        np.testing.assert_allclose(q[:5], 0)
        self.assertGreater(q[5], 0)

    def test_estop_holds_until_start(self):
        self.j.update(pad(back=True, rb=True), 0.01)
        q = self.run_for(pad(ly=1.0, rb=True), 0.5)
        np.testing.assert_allclose(q, 0)
        self.j.update(pad(start=True, rb=True), 0.01)
        q = self.run_for(pad(ly=1.0, rb=True), 0.5)
        self.assertGreater(q[1], 0)

    def test_limits_respected(self):
        q = self.run_for(pad(ly=1.0, rb=True), 20.0)
        self.assertLessEqual(q[1], 1.5)

    def test_disconnect_holds(self):
        self.run_for(pad(ly=1.0, rb=True), 0.2)
        before = self.j.target.copy()
        s = pad(ly=1.0, rb=True)
        s.connected = False
        q = self.run_for(s, 0.5)
        np.testing.assert_allclose(q, before)

    def test_home(self):
        self.j.target[:] = 0.5
        self.j.update(pad(a=True, rb=True), 0.01)
        q = self.run_for(pad(rb=True), 5.0)
        np.testing.assert_allclose(q, 0, atol=1e-9)
