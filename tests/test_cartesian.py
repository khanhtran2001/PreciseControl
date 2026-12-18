import unittest

import numpy as np

from precisecontrol.jog import CART_MODE, LOCKS, Jogger, lock_label
from precisecontrol.kinematics import Kinematics
from precisecontrol.sim import SimTwin

from .helpers import needs_model, pad

# a comfortable working pose: arm reaching forward and down
WORK = np.array([0.0, 0.3, 0.3, 0.9, 0.0, 0.3])


def tap(j, button):
    j.update(pad(**{button: True, "rb": True}), 0.01)
    j.update(pad(rb=True), 0.01)


@needs_model
class TestKinematics(unittest.TestCase):
    def setUp(self):
        self.k = Kinematics()

    def test_ik_recovers_fk(self):
        rng = np.random.default_rng(0)
        for _ in range(20):
            q = WORK + np.r_[rng.uniform(-0.3, 0.3, 4), 0, 0]
            goal = self.k.pose(q)
            sol, perr, aerr = self.k.ik(goal, WORK)
            self.assertLess(perr, 1e-4)
            self.assertLess(aerr, np.deg2rad(0.2))

    def test_pitch_is_smooth_through_straight_down(self):
        # wrist flex sweep around pointing down: pitch must change monotonically, no jump
        ps = [self.k.pose(np.array([0, 0.3, 0.3, w, 0, 0]))[3] for w in np.linspace(0.5, 1.6, 40)]
        d = np.diff(ps)
        self.assertTrue(np.all(d < 0) or np.all(d > 0))
        self.assertLess(np.max(np.abs(d)), 0.1)


@needs_model
class TestCartesianJog(unittest.TestCase):
    def setUp(self):
        sim = SimTwin()
        self.j = Jogger(sim.lo, sim.hi, WORK, kin=Kinematics(model=sim.model))
        tap(self.j, "y")
        self.assertEqual(self.j.mode, CART_MODE)
        self.p0 = self.j.kin.pose(self.j.target)

    def run_for(self, state, seconds, dt=0.01):
        for _ in range(int(round(seconds / dt))):
            self.j.update(state, dt)
        return self.j.kin.pose(self.j.target)

    def set_lock(self, name):
        for _ in range(len(LOCKS)):
            if lock_label(self.j.lock, self.j.frame) == name:
                return
            tap(self.j, "x")
        raise AssertionError(f"no lock {name}")

    def test_z_down_keeps_x_y_and_pitch(self):
        p = self.run_for(pad(ry=-1.0, rb=True), 2.0)  # fine: 10 mm/s
        self.assertAlmostEqual(p[2] - self.p0[2], -0.020, delta=0.001)
        np.testing.assert_allclose(p[:2], self.p0[:2], atol=2e-4)
        self.assertLess(abs(p[3] - self.p0[3]), np.deg2rad(0.5))

    def test_z_only_lock_ignores_other_axes(self):
        self.set_lock("Z ONLY")
        p = self.run_for(pad(ly=1.0, lx=1.0, ry=1.0, rb=True), 1.0)
        np.testing.assert_allclose(p[:2], self.p0[:2], atol=2e-4)
        self.assertGreater(p[2] - self.p0[2], 0.008)

    def test_xy_plane_lock_holds_height(self):
        self.set_lock("X + Y PLANE")
        p = self.run_for(pad(ly=0.8, lx=-0.7, ry=1.0, rb=True), 2.0)
        self.assertAlmostEqual(p[2], self.p0[2], delta=2e-4)
        self.assertGreater(np.linalg.norm(p[:2] - self.p0[:2]), 0.01)

    def test_step_mode_moves_exactly_one_mm_per_flick(self):
        while self.j.speed != 3:
            tap(self.j, "lb")
        for _ in range(5):
            self.j.update(pad(ry=1.0, rb=True), 0.01)
            self.j.update(pad(ry=1.0, rb=True), 0.01)  # held: still one step
            self.j.update(pad(rb=True), 0.01)
        p = self.j.kin.pose(self.j.target)
        self.assertAlmostEqual(p[2] - self.p0[2], 0.005, delta=1e-4)
        np.testing.assert_allclose(p[:2], self.p0[:2], atol=1e-4)

    def test_out_of_reach_stops_instead_of_drifting(self):
        tap(self.j, "lb")
        tap(self.j, "lb")
        tap(self.j, "lb")
        tap(self.j, "lb")  # back to coarse
        p = self.run_for(pad(ly=1.0, rb=True), 15.0)  # push forward far beyond reach
        self.assertTrue(self.j.at_limit)
        self.assertAlmostEqual(p[1], self.p0[1], delta=1e-3)
        self.assertAlmostEqual(p[2], self.p0[2], delta=1e-3)

    def test_wrist_roll_and_pitch(self):
        q = self.j.target.copy()
        self.run_for(pad(rx=1.0, rb=True), 1.0)
        self.assertLess(self.j.target[4], q[4] - 0.05)
        p = self.run_for(pad(up=True, rb=True), 1.0)
        self.assertGreater(p[3], self.p0[3] + 0.1)
        np.testing.assert_allclose(p[:3], self.p0[:3], atol=5e-4)
