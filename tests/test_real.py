"""The real-arm path, against a fake servo bus (no hardware)."""
import unittest

import numpy as np

from precisecontrol.controller import Controller
from precisecontrol.gamepad import PadState
from precisecontrol.jog import Jogger
from precisecontrol.kinematics import Kinematics
from precisecontrol.robot import (MAX_JOINT_SPEED, ArmBridge, Calibration, TRACK_TIME)
from precisecontrol.sim import SimTwin

from .helpers import needs_model, pad

# khanh's follower calibration (bench_2026-12-11 copy)
CAL = {
    "shoulder_pan": {"id": 1, "range_min": 914, "range_max": 2919},
    "shoulder_lift": {"id": 2, "range_min": 715, "range_max": 3109},
    "elbow_flex": {"id": 3, "range_min": 1013, "range_max": 3209},
    "wrist_flex": {"id": 4, "range_min": 812, "range_max": 3141},
    "wrist_roll": {"id": 5, "range_min": 0, "range_max": 4095},
    "gripper": {"id": 6, "range_min": 1779, "range_max": 3251},
}
SIM_LO = np.array([-1.92, -1.75, -1.69, -1.66, -2.74, -0.1745])
SIM_HI = np.array([1.92, 1.75, 1.69, 1.66, 2.84, 1.745])


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class FakeArm:
    """Servos that move toward the goal at a fixed speed; a joint can be 'blocked'."""

    def __init__(self, counts, clock, speed=3000.0):
        self.pos = np.array(counts, float)
        self.goal = self.pos.copy()
        self.torque_on = False
        self.clock, self.speed, self.t = clock, speed, clock()
        self.blocked = set()
        self.writes = 0
        self.closed = False

    def _step(self):
        dt = self.clock() - self.t
        self.t = self.clock()
        if self.torque_on:
            d = np.clip(self.goal - self.pos, -self.speed * dt, self.speed * dt)
            for j in self.blocked:
                d[j] = 0
            self.pos += d

    def read_counts(self):
        self._step()
        return self.pos.copy()

    def write_counts(self, c):
        self._step()
        self.goal = np.array(c, float)
        self.writes += 1
        return True

    def torque(self, on):
        self.torque_on = on
        return True

    def close(self):
        self.closed = True


class TestCalibration(unittest.TestCase):
    def test_round_trip_and_mid_is_zero(self):
        cal = Calibration(CAL, SIM_LO, SIM_HI)
        np.testing.assert_allclose(cal.to_rad(cal.mid)[:5], 0)
        q = np.array([0.3, -0.5, 0.7, -0.2, 1.0, 0.8])
        np.testing.assert_allclose(cal.to_rad(cal.to_counts(q)), q, atol=1e-9)

    def test_gripper_maps_range_to_model_range(self):
        cal = Calibration(CAL, SIM_LO, SIM_HI)
        self.assertAlmostEqual(cal.to_rad(np.r_[cal.mid[:5], 1779])[5], SIM_LO[5])
        self.assertAlmostEqual(cal.to_rad(np.r_[cal.mid[:5], 3251])[5], SIM_HI[5])

    def test_goals_never_leave_calibrated_range(self):
        cal = Calibration(CAL, SIM_LO, SIM_HI)
        c = cal.to_counts(np.full(6, 10.0))
        self.assertTrue(np.all(c <= cal.mx) and np.all(c >= cal.mn))

    def test_zero_b(self):
        cal = Calibration(CAL, SIM_LO, SIM_HI, zero="B")
        np.testing.assert_allclose(cal.to_rad(np.full(6, 2047.0))[:5], 0)


class TestBridge(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.cal = Calibration(CAL, SIM_LO, SIM_HI)
        self.arm = FakeArm(self.cal.to_counts(np.array([0.1, 0.2, 0.3, 0.4, 0.0, 0.5])), self.clock)

    def test_read_only_never_writes(self):
        b = ArmBridge(self.arm, self.cal, armed=False, clock=self.clock)
        b.start()
        self.assertIsNone(b.command(np.zeros(6), 0.01))
        self.assertEqual(self.arm.writes, 0)
        self.assertFalse(self.arm.torque_on)

    def test_start_holds_present_pose_no_jump(self):
        b = ArmBridge(self.arm, self.cal, armed=True, clock=self.clock)
        q = b.start()
        np.testing.assert_allclose(q, [0.1, 0.2, 0.3, 0.4, 0.0, 0.5], atol=2e-3)
        np.testing.assert_allclose(self.arm.goal, self.arm.pos, atol=1)
        self.assertTrue(self.arm.torque_on)

    def test_speed_cap(self):
        b = ArmBridge(self.arm, self.cal, armed=True, clock=self.clock)
        q0 = b.start()
        far = q0.copy()
        far[1] += 1.0
        b.read()
        g = b.command(far, 0.01)
        self.assertAlmostEqual(g[1] - q0[1], MAX_JOINT_SPEED * 0.01, delta=3e-3)

    def test_watchdog_trips_on_blocked_joint_and_holds(self):
        b = ArmBridge(self.arm, self.cal, armed=True, clock=self.clock)
        q0 = b.start()
        self.arm.blocked.add(1)
        target = q0.copy()
        target[1] += 0.6
        tripped = False
        for _ in range(200):
            self.clock.t += 0.01
            b.read()
            if b.command(target, 0.01) is None:
                tripped = True
                break
        self.assertTrue(tripped)
        self.assertEqual(b.faults[-1][1], "tracking")
        self.assertIn("shoulder_lift", b.faults[-1][2])
        # the goal is now where the arm is: it stopped pushing
        self.assertLess(abs(b.goal[1] - b.q[1]), 1e-6)


@needs_model
class TestControllerReal(unittest.TestCase):
    def make(self, mode="armed", pad_fn=None):
        self.clock = Clock()
        sim = SimTwin()
        cal = Calibration(CAL, sim.lo, sim.hi)
        self.arm = FakeArm(cal.to_counts(np.array([0.0, 0.3, 0.3, 0.9, 0.0, 0.3])), self.clock)
        jog = Jogger(sim.lo, sim.hi, np.zeros(6), kin=Kinematics(model=sim.model))
        self.state = PadState()
        scripted = type("P", (), {"read": lambda s: self.state, "name": "test"})()
        bridge = ArmBridge(self.arm, cal, armed=(mode == "armed"), clock=self.clock)
        self.ctl = Controller(sim, jog, scripted, bridge=bridge, mode=mode, clock=self.clock)
        self.ctl.start()
        return self.ctl

    def run_for(self, state, seconds):
        self.state = state
        for _ in range(int(round(seconds / 0.01))):
            self.clock.t += 0.01
            self.ctl.tick(0.01)

    def test_jog_starts_from_real_pose_and_twin_mirrors_it(self):
        ctl = self.make()
        np.testing.assert_allclose(ctl.jog.target[:4], [0.0, 0.3, 0.3, 0.9], atol=2e-3)
        self.run_for(pad(ly=1.0, rb=True), 1.0)  # J2 up at "fine"
        self.run_for(pad(), 0.5)
        np.testing.assert_allclose(ctl.sim.q(), ctl.measured, atol=1e-6)
        self.assertGreater(ctl.measured[1], 0.3 + 0.1)

    def test_releasing_deadman_stops_at_once(self):
        ctl = self.make()
        self.run_for(pad(ly=1.0, rb=True), 0.5)
        g = ctl.bridge.goal.copy()
        self.run_for(pad(ly=1.0), 0.5)
        np.testing.assert_allclose(ctl.bridge.goal, g, atol=1e-9)

    def test_fault_goes_to_estop_and_start_resyncs(self):
        ctl = self.make()
        self.arm.blocked.add(1)
        while ctl.jog.speed != 0:  # coarse, so the lag builds fast
            self.run_for(pad(lb=True), 0.01)
            self.run_for(pad(), 0.01)
        self.run_for(pad(ly=1.0, rb=True), 1.0 + TRACK_TIME)
        self.assertTrue(ctl.jog.estop)
        self.assertTrue(any("FAULT" in e for _, e in ctl.events))
        self.arm.blocked.clear()
        self.run_for(pad(start=True, rb=True), 0.01)
        self.assertFalse(ctl.jog.estop)
        np.testing.assert_allclose(ctl.jog.target, ctl.measured, atol=1e-6)

    def test_mirror_follows_hand_motion_and_never_writes(self):
        ctl = self.make(mode="mirror")
        self.arm.pos[2] += 300  # someone moves the elbow by hand
        self.run_for(pad(ly=1.0, rb=True), 0.1)
        self.assertEqual(self.arm.writes, 0)
        np.testing.assert_allclose(ctl.sim.q(), ctl.measured, atol=1e-6)
        self.assertAlmostEqual(ctl.measured[2], 0.3 + 300 * 2 * np.pi / 4095, delta=2e-3)


@needs_model
class TestHandoffHook(TestControllerReal):
    def test_external_drives_until_failure_then_gamepad_has_it(self):
        ctl = self.make()
        q_ext = ctl.measured.copy()
        q_ext[0] += 0.05
        ctl.set_external(q_ext)
        self.run_for(pad(), 0.5)
        self.assertAlmostEqual(ctl.measured[0], q_ext[0], delta=3e-3)
        ctl.handoff("contact monitor fired")
        self.assertEqual(ctl.source, "gamepad")
        g = ctl.bridge.goal.copy()
        self.run_for(pad(), 0.3)  # nobody touches the pad: the arm holds
        np.testing.assert_allclose(ctl.bridge.goal, g, atol=1e-9)
        self.run_for(pad(ly=1.0, rb=True), 0.5)
        self.assertGreater(ctl.measured[1], g[1] + 0.02)

    def test_pressing_deadman_takes_over_from_external(self):
        ctl = self.make()
        ctl.set_external(ctl.measured + 0.02)
        self.run_for(pad(rb=True), 0.05)
        self.assertEqual(ctl.source, "gamepad")


class TestPortAndTorque(unittest.TestCase):
    def test_find_port_messages(self):
        from unittest import mock
        from precisecontrol import robot
        with mock.patch.object(robot, "list_ports", return_value=[]):
            with self.assertRaisesRegex(IOError, "No USB serial port"):
                robot.find_port("auto")
        with mock.patch.object(robot, "list_ports", return_value=["/dev/ttyACM1"]):
            self.assertEqual(robot.find_port("auto"), "/dev/ttyACM1")
            with self.assertRaisesRegex(IOError, "ttyACM1"):
                robot.find_port("/dev/ttyACM0")
        with mock.patch.object(robot, "list_ports", return_value=["/dev/ttyACM0", "/dev/ttyUSB0"]):
            with self.assertRaisesRegex(IOError, "Several"):
                robot.find_port("auto")

    def test_torque_limit_set_before_torque_on(self):
        clock = Clock()
        cal = Calibration(CAL, SIM_LO, SIM_HI)
        arm = FakeArm(cal.mid, clock)
        calls = []
        arm.set_torque_limit = lambda f: calls.append(("limit", f, arm.torque_on)) or True
        ArmBridge(arm, cal, armed=True, clock=clock, torque_limit=0.4).start()
        self.assertEqual(calls, [("limit", 0.4, False)])
