"""Does a module fit its socket? Call these from the module's own test, with nothing else plugged in.

    class TestWorld(unittest.TestCase):
        def test_plugs_in(self):
            check_mode(self, CartesianMode("WORLD", kin, frame), q0)

They check the promises in contracts/ports.py that every module of that kind makes, not whether the
maths is right: that is the module's own test.
"""
import numpy as np

from precisecontrol.contracts.commands import Command
from precisecontrol.contracts.ports import Driven, Result
from precisecontrol.contracts.state import JogState, RobotState


def check_input(t, source):
    """Give it a source that is NOT connected."""
    t.assertIsInstance(source.name, str)
    t.assertFalse(source.connected, "pass an input whose device is unplugged")
    jog = JogState(deadman=True)
    commands = source.poll(jog)
    for c in commands:
        t.assertIsInstance(c, Command)
        t.assertNotIn(c.kind, ("jog", "gripper"), "an unplugged input asked for a move")
        t.assertEqual(c.source, source.name)
    t.assertEqual(jog, JogState(deadman=True), "poll() changed the jog state")


def check_mode(t, mode, q0, amount=1e-3):
    q0 = np.array(q0, float)
    before = q0.copy()
    t.assertTrue(mode.axes)
    for axis, unit in mode.axes.items():
        t.assertIn(unit, ("m", "rad"))
        mode.begin(q0)
        there = mode.move(axis, amount, q0)
        t.assertIsInstance(there, Result)
        t.assertEqual(there.refused, "", f"{axis}: refused a small move from the test pose")
        t.assertIsNot(there.q, q0, f"{axis}: returned the same array")
        t.assertEqual(np.shape(there.q), (6,))
        t.assertGreater(np.abs(there.q - q0).max(), 0, f"{axis}: did not move")
        back = mode.move(axis, -amount, there.q)
        np.testing.assert_allclose(back.q, q0, atol=2e-3, err_msg=f"{axis}: +/- does not come back")
    np.testing.assert_array_equal(q0, before, "move() changed q_target in place")


def check_kinematics(t, kin, q):
    q = np.array(q, float)
    p, r = kin.pose(q), kin.rotation(q)
    t.assertEqual(np.shape(p), (4,))
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-6)
    back, pos_err, pitch_err = kin.ik(p, q + 0.02)
    t.assertLess(pos_err, 1e-4)
    t.assertLess(pitch_err, 1e-2)
    np.testing.assert_allclose(kin.pose(back)[:3], p[:3], atol=1e-4)


def check_arm(t, arm):
    """Never run this on the real arm: it moves J1 by 1 degree."""
    t.assertEqual(arm.kind, "sim", "contract checks are for simulated and fake arms only")
    state, reason = arm.status()
    t.assertIsInstance(state, str)
    t.assertIsInstance(reason, str)
    q = arm.read()
    t.assertEqual(np.shape(q), (6,))
    goal = q + np.deg2rad([1, 0, 0, 0, 0, 0])
    for _ in range(100):
        arm.send(goal, 0.01)
    t.assertLess(abs(arm.read()[0] - goal[0]), np.deg2rad(0.5), "did not go where it was sent")
    arm.close()


def check_safety(t, make, arm, max_speed):
    """make(arm) -> Safety. `arm` is a fake with .sent (goals) and .q (None = lost)."""
    s = make(arm)
    q0 = s.read()
    out = s.drive(q0 + 1.0, 0.01)                        # a jump of 57 degrees
    t.assertIsInstance(out, Driven)
    t.assertLessEqual(np.abs(arm.sent[-1] - q0).max(), max_speed * 0.01 + 1e-9, "the goal jumped")
    first = s.hold(0.01).q_goal
    arm.q = arm.q - 0.01                                 # the arm sags a little
    s.read()
    np.testing.assert_array_equal(s.hold(0.01).q_goal, first, "hold() follows a sagging arm")
    n = len(arm.sent)
    arm.q = None
    t.assertIsNone(s.read())
    s.drive(q0, 0.01)
    t.assertEqual(len(arm.sent), n, "sent a goal to an arm that does not answer")
    s.close()
    t.assertTrue(arm.closed)


def check_observer(t, observer):
    observer.update(RobotState())                        # nothing connected yet: every field empty
    q = np.zeros(6)
    observer.update(RobotState(t=0.01, q_measured=q, q_target=q, q_goal=q,
                               tcp_measured=np.zeros(4), tcp_target=np.zeros(4)))
    observer.close()
