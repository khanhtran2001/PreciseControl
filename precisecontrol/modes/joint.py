"""JOINT: one joint turns.

YOURS TO WRITE (M3). The idea: a jog is a speed added up over time, target[j] += speed * dt.
Today's version to compare with afterwards: today/jog.py, _jog_joint.
"""
from .base import Result


class JointMode:
    name = "JOINT"
    axes = ("J1", "J2", "J3", "J4", "J5")

    def __init__(self, lo, hi):
        self.lo, self.hi = lo, hi     # joint limits, rad

    def apply(self, command, state, q_target, dt) -> Result:
        raise NotImplementedError("M3: JOINT mode")
