"""JOINT: one joint turns.

STAND-IN (trial): today's maths from today/jog.py, so the demo runs. YOURS TO WRITE in M3.
The idea: a jog is a speed added up over time, target[j] += speed * dt.
"""
import numpy as np

from ..core.state import LEVELS
from .base import Result


class JointMode:
    name = "JOINT"
    axes = ("J1", "J2", "J3", "J4", "J5")

    def __init__(self, lo, hi):
        self.lo, self.hi = lo, hi     # joint limits, rad

    def apply(self, command, state, q_target, dt) -> Result:
        j, v = self.axes.index(command.args["axis"]), command.args["value"]
        level = LEVELS[state.override]
        q = q_target.copy()
        q[j] += v * (level.joint_step if command.args["how"] == "step" else level.joint * dt)
        q = np.clip(q, self.lo, self.hi)
        if v and q[j] == q_target[j]:
            return Result(refused=f"J{j + 1} is at its limit")
        return Result(q)
