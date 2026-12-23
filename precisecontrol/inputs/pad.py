"""PadInput: PadState -> Commands. The only place that knows which button does what.

R1 deadman, face buttons 1 mode, 2 position lock, 4 axis lock, L1 speed, SELECT E-STOP, START clear,
D-pad picks the joint (JOINT) or tilts the tool (WORLD), L2/R2 gripper.
Reading the pad itself stays in inputs/gamepad.py.
"""
from ..commands import Command
from ..core.state import LEVELS
from .gamepad import Edges, deadzone

FLICK = 0.6   # stick deflection that counts as one flick on the step-only levels
STICKS = {    # stick -> (axis, sign) in the Cartesian modes
    "ly": ("X", 1), "lx": ("Y", -1), "ry": ("Z", 1), "rx": ("R", -1)}


class PadInput:
    name = "pad"

    def __init__(self):
        self.edges = Edges()
        self._out = {}       # stick -> -1/0/1: beyond FLICK or not, last tick

    def poll(self, pad, state):
        """Commands for this tick. `state` (JogState) is only read."""
        out = []
        send = lambda kind, **args: out.append(Command(kind, args, source=self.name))
        pressed = self.edges.update(pad)
        held = pad.connected and pad.held("rb")
        if held != state.deadman:
            send("deadman", on=held)
        if "back" in pressed:
            send("estop")
        if "start" in pressed and state.estop:
            send("clear_estop")
        if "y" in pressed:
            send("set_coord", to="next")
        if "lb" in pressed:
            send("set_override", to="next")
        if "b" in pressed:
            send("position_lock", on=not state.position_lock)

        joint = state.coord == "JOINT"
        if joint:
            for b, to in (("right", "next"), ("left", "prev")):
                if b in pressed:
                    send("select_joint", to=to)
            if state.stick_centre_pending and deadzone(pad.ly) == 0:
                send("stick_centred")
        elif "x" in pressed:
            send("set_lock", to="next")

        flicks = self._flicks(pad)
        if not held:
            return out
        steps_only = LEVELS[state.override].joint == 0
        sticks = {"ly": (f"J{state.joint + 1}", 1)} if joint else STICKS
        if steps_only:
            # one axis per flick: the stick that is pushed furthest
            for name in sorted(set(flicks) & set(sticks), key=lambda n: -abs(getattr(pad, n)))[:1]:
                axis, sign = sticks[name]
                send("jog", axis=axis, value=sign * flicks[name], how="step")
        else:
            for name, (axis, sign) in sticks.items():
                v = deadzone(getattr(pad, name))
                if v:
                    send("jog", axis=axis, value=sign * v, how="speed")
        if not joint:
            for b, v in (("up", 1), ("down", -1)):
                if steps_only and b in pressed:
                    send("jog", axis="P", value=v, how="step")
                elif not steps_only and pad.held(b):
                    send("jog", axis="P", value=v, how="speed")
        if pad.rt != pad.lt:
            send("gripper", value=pad.rt - pad.lt, how="speed")
        return out

    def _flicks(self, pad):
        out = {}
        for n in STICKS:
            v = getattr(pad, n)
            now = 1 if v > FLICK else -1 if v < -FLICK else 0
            if now and self._out.get(n, 0) != now:
                out[n] = now
            self._out[n] = now
        return out
