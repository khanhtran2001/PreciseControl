"""JOINT: one joint turns. Plugs into contracts.ports.Mode.

YOURS TO WRITE (M3). The idea: a jog is many small amounts added up, target[j] += amount.
Today's version to compare with afterwards: today/jog.py, _jog_joint.
"""


class JointMode:
    name = "JOINT"
    axes = {"J1": "rad", "J2": "rad", "J3": "rad", "J4": "rad", "J5": "rad"}

    def __init__(self, lo, hi):
        self.lo, self.hi = lo, hi     # joint limits, rad

    def begin(self, q_target):
        pass                          # nothing to remember between moves

    def move(self, axis, amount, q_target):
        raise NotImplementedError("M3: JOINT mode")
