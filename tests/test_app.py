"""The socket board with fakes in every socket, and the modules that exist, checked one at a time."""
import unittest

import numpy as np

from precisecontrol.app import App
from precisecontrol.contracts.commands import Command
from precisecontrol.kinematics import Kinematics
from precisecontrol.sim import SimArm, SimTwin

from . import contract_checks as check
from .fake_modules import (FakeArm, FakeControl, FakeKinematics, OneJointMode, Recorder, ScriptedInput,
                           SpeedCapSafety)
from .helpers import needs_model

DT = 0.01
JOG = Command("jog", {"axis": "J1", "value": 1, "how": "step"}, source="script")
STOP, CLEAR = Command("estop", source="script"), Command("clear_estop", source="script")


def app(*ticks, arm=None, extra=(), observers=()):
    a = App([ScriptedInput(*ticks), *extra], FakeControl(), SpeedCapSafety(arm or FakeArm()),
            FakeKinematics(), [Recorder(), *observers])
    a.arm, a.seen = a.safety._arm, a.observers[0].states
    return a


def run(a, n):
    for _ in range(n):
        a.tick(DT)
    return a.seen[-1]


class TestApp(unittest.TestCase):
    def test_a_command_reaches_the_arm_and_the_observers(self):
        s = run(app([JOG]), 10)
        self.assertAlmostEqual(np.rad2deg(s.q_measured[0]), 1.0)
        self.assertEqual((s.last_command, s.refused), ("script: jog J1 1 step", ""))

    def test_starts_from_where_the_arm_is(self):
        a = app(arm=FakeArm(np.full(6, 0.5)))
        run(a, 5)
        np.testing.assert_allclose(a.arm.sent[-1], 0.5)

    def test_estop_holds_and_refuses_then_continues_without_a_jump(self):
        a = app([JOG], [STOP], [JOG], [CLEAR])
        s = run(a, 3)
        self.assertEqual(s.refused, "E-STOP is on")
        held = a.arm.q.copy()
        run(a, 20)
        np.testing.assert_allclose(a.arm.q, held)

    def test_fault_becomes_an_estop(self):
        a = app()
        run(a, 2)
        a.safety.fault = "J2 is blocked"
        s = run(a, 2)
        self.assertTrue(s.jog.estop)
        self.assertTrue(any("J2 is blocked" in text for _, text in s.events))

    def test_lost_arm_gets_no_goals_and_restarts_from_its_new_pose(self):
        a = app([], [], [JOG])
        run(a, 2)
        a.arm.q = None
        n = len(a.arm.sent)
        s = run(a, 3)
        self.assertEqual((len(a.arm.sent), s.connection), (n, "LOST"))
        a.arm.q = np.full(6, 0.3)
        run(a, 5)
        np.testing.assert_allclose(a.arm.q, 0.3)

    def test_broken_input_is_unplugged_and_stops_the_arm(self):
        class Broken(ScriptedInput):
            def poll(self, jog):
                raise OSError("pad gone")
        a = app(extra=[Broken(name="pad")])
        a.control.jog.deadman = True
        s = run(a, 2)
        self.assertTrue(s.jog.estop)
        self.assertFalse(s.jog.deadman)
        self.assertNotIn("pad", s.inputs)

    def test_broken_screen_does_not_stop_control(self):
        class Broken(Recorder):
            def update(self, state):
                raise RuntimeError("screen crashed")
        s = run(app([], [JOG], observers=[Broken()]), 10)
        self.assertAlmostEqual(np.rad2deg(s.q_measured[0]), 1.0)

    def test_observers_get_a_copy(self):
        a = app([JOG])
        s = run(a, 5)
        s.q_target[:] = 9
        s.jog.estop = True
        self.assertLess(a.control.q_target.max(), 1)
        self.assertFalse(a.control.jog.estop)


class TestFakesFitTheirSockets(unittest.TestCase):
    def test_all(self):
        q = np.zeros(6)
        check.check_input(self, ScriptedInput([JOG], connected=False))
        check.check_mode(self, OneJointMode(), q)
        check.check_kinematics(self, FakeKinematics(), q)
        check.check_arm(self, FakeArm())
        check.check_safety(self, SpeedCapSafety, FakeArm(), SpeedCapSafety.MAX_SPEED)
        check.check_observer(self, Recorder())


@needs_model
class TestRealModulesFitTheirSockets(unittest.TestCase):
    def test_kinematics(self):
        check.check_kinematics(self, Kinematics(), [0.2, -0.3, 0.5, 0.4, 0.1, 0.0])

    def test_simulated_arm(self):
        sim = SimTwin()
        sim.reset(np.zeros(6))
        check.check_arm(self, SimArm(sim))

    def test_swap_the_fake_arm_for_the_simulation(self):
        """Same app, same everything, one socket changed."""
        sim = SimTwin()
        sim.reset(np.zeros(6))
        a = App([ScriptedInput(*[[JOG]] * 20)], FakeControl(), SpeedCapSafety(SimArm(sim)),
                Kinematics(model=sim.model), [Recorder()])
        for _ in range(150):
            a.tick(DT)
        s = a.observers[0].states[-1]
        self.assertAlmostEqual(np.rad2deg(s.q_measured[0]), 20.0, delta=0.5)
        self.assertGreater(abs(s.tcp_measured[1]), 0.05)   # the tool really swung sideways
