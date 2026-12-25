"""The socket board: the one loop that joins the modules. It knows the ports, not who is behind them.

    inputs -> control -> safety (-> arm)
                 every tick: one RobotState -> observers
"""
from dataclasses import replace

import numpy as np

from .contracts.commands import Command
from .contracts.ports import Control, Kinematics, Safety
from .contracts.state import RobotState

QUIET = ("jog", "gripper", "deadman", "stick_centred")   # too frequent for the event list
KEEP_EVENTS = 50                                          # chosen: enough for a screen


class App:
    def __init__(self, inputs, control: Control, safety: Safety, kin: Kinematics, observers=()):
        self.inputs, self.observers = list(inputs), list(observers)
        self.control, self.safety, self.kin = control, safety, kin
        self.t = 0.0
        self.events = ()
        self.last_command = self.refused = ""
        self._synced = False      # the target starts from the measured pose, once we have one
        self._was_estop = False

    def event(self, text):
        self.events = (self.events + ((self.t, text),))[-KEEP_EVENTS:]

    def tick(self, dt):
        self.t += dt
        control = self.control
        q = self.safety.read()
        control.tick(dt)
        if q is None:
            self._synced = False                   # lost the arm: start again from where it comes back
        elif not self._synced:
            control.sync_to(q)
            self._synced = True

        for source in list(self.inputs):
            try:
                commands = source.poll(control.jog)
            except Exception as e:                 # a broken input must not keep the arm moving
                self.inputs.remove(source)
                self.event(f"{source.name} failed and was unplugged: {e}")
                commands = [Command("deadman", {"on": False}, source=source.name),
                            Command("estop", source=source.name)]
            for c in commands:
                self._handle(c, dt)

        goal = None
        if q is not None:
            if control.jog.estop:
                if not self._was_estop:
                    control.sync_to(q)
                goal = self.safety.hold(dt).q_goal
            else:
                out = self.safety.drive(control.q_target, dt)
                goal = out.q_goal
                if out.fault:
                    self.event(f"FAULT {out.fault}")
                    self._handle(Command("estop", source="safety"), dt)
                    control.sync_to(q)
        self._was_estop = control.jog.estop
        self._publish(q, goal)

    def _handle(self, c, dt):
        r = self.control.handle(c, dt)
        text = " ".join([f"{c.source}: {c.kind}", *map(str, c.args.values())])
        if c.kind not in ("deadman", "stick_centred"):
            self.last_command, self.refused = text, r.refused
        if c.kind not in QUIET:
            self.event(text + (f" REFUSED: {r.refused}" if r.refused else ""))

    def _publish(self, q, goal):
        copy = lambda v: None if v is None else np.array(v, float)
        target = self.control.q_target
        connection, reason = self.safety.status()
        state = RobotState(
            t=self.t, arm=self.safety.kind, connection=connection, connection_reason=reason,
            q_measured=copy(q), q_target=copy(target), q_goal=copy(goal),
            tcp_measured=None if q is None else self.kin.pose(q), tcp_target=self.kin.pose(target),
            jog=replace(self.control.jog), inputs={i.name: i.connected for i in self.inputs},
            last_command=self.last_command, refused=self.refused, why_idle=self.control.why_idle(),
            events=self.events)
        for o in list(self.observers):
            try:
                o.update(state)
            except Exception as e:                 # a broken screen must not stop the control loop
                self.observers.remove(o)
                self.event(f"{type(o).__name__} failed and was unplugged: {e}")

    def close(self):
        """The arm first, then the watchers."""
        self.safety.close()
        for o in self.observers:
            o.close()
