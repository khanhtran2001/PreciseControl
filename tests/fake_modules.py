"""The simplest thing that fits each socket. Use them to build one module with all others faked."""
import numpy as np

from precisecontrol.contracts.ports import Driven, Result
from precisecontrol.contracts.state import JogState


class ScriptedInput:
    """Sends the given lists of commands, one list per tick."""

    def __init__(self, *ticks, name="script", connected=True):
        self.ticks, self.name, self.connected = list(ticks), name, connected

    def poll(self, jog):
        return self.ticks.pop(0) if self.ticks and self.connected else []


class OneJointMode:
    name = "JOINT"
    axes = {"J1": "rad"}

    def begin(self, q_target):
        pass

    def move(self, axis, amount, q_target):
        q = q_target.copy()
        q[0] += amount
        return Result(q)


class FakeControl:
    """Every jog is one 1-degree step. No rules, except E-STOP."""

    def __init__(self, mode=None):
        self.jog, self.q_target, self.mode = JogState(), np.zeros(6), mode or OneJointMode()

    def tick(self, dt):
        pass

    def handle(self, c, dt):
        if c.kind in ("estop", "clear_estop"):
            self.jog.estop = c.kind == "estop"
        elif c.kind == "deadman":
            self.jog.deadman = c.args["on"]
        elif c.kind == "jog":
            if self.jog.estop:
                return Result(refused="E-STOP is on")
            r = self.mode.move(c.args["axis"], c.args["value"] * np.deg2rad(1), self.q_target)
            if r.q is not None:
                self.q_target = r.q
            return r
        return Result()

    def sync_to(self, q):
        self.q_target = np.array(q, float)
        self.mode.begin(self.q_target)

    def why_idle(self):
        return "E-STOP is on" if self.jog.estop else ""


class FakeKinematics:
    """The tool sits at (J1, J2, J3), pitch = J4. Wrong for any real arm, handy for a test."""
    lo, hi = np.full(6, -2.0), np.full(6, 2.0)

    def pose(self, q):
        return np.array(q[:4], float)

    def ik(self, target, q0):
        return np.r_[target, q0[4:]], 0.0, 0.0

    def rotation(self, q):
        return np.eye(3)


class FakeArm:
    """Goes where it is sent at once. q = None: it does not answer."""
    kind = "sim"

    def __init__(self, q=None):
        self.q = np.zeros(6) if q is None else np.array(q, float)
        self.sent, self.closed = [], False

    def read(self):
        return None if self.q is None else self.q.copy()

    def send(self, q_goal, dt):
        self.sent.append(np.array(q_goal, float))
        if self.q is not None:
            self.q = self.sent[-1].copy()

    def status(self):
        return ("LOST", "no answer") if self.q is None else ("CONNECTED", "fake")

    def close(self):
        self.closed = True


class SpeedCapSafety:
    """Only a speed cap and hold. NOT enough for a real arm: that is arm/bridge.py's job."""
    MAX_SPEED = 1.0   # rad/s, chosen for tests

    def __init__(self, arm):
        self._arm = arm
        self.q = self.goal = self.held = None
        self.fault = ""            # set by a test to pretend the watchdog tripped

    def read(self):
        self.q = self._arm.read()
        if self.q is None:
            self.goal = self.held = None
        return self.q

    def drive(self, q_target, dt):
        if self.q is None or self.fault:
            return Driven(fault=self.fault)
        self.held = None
        start = self.q if self.goal is None else self.goal
        step = self.MAX_SPEED * dt
        self.goal = start + np.clip(q_target - start, -step, step)
        self._arm.send(self.goal, dt)
        return Driven(self.goal)

    def hold(self, dt):
        if self.q is None:
            return Driven()
        if self.held is None:
            self.held = self.q.copy()
        self.goal = self.held
        self._arm.send(self.held, dt)
        return Driven(self.held)

    def status(self):
        return self._arm.status()

    @property
    def kind(self):
        return self._arm.kind

    def close(self):
        self._arm.close()


class Recorder:
    def __init__(self):
        self.states, self.closed = [], False

    def update(self, state):
        self.states.append(state)

    def close(self):
        self.closed = True
