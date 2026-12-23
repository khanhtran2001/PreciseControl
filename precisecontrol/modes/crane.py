"""CRANE: turn, reach and height, like a crane (cylindrical coordinates around the base axis).

YOURS TO WRITE (M6). The idea: change one of (angle, radius, height), then inverse kinematics.
"""
from .base import Result


class CraneMode:
    name = "CRANE"
    axes = ("TURN", "REACH", "HEIGHT")

    def __init__(self, kin):
        self.kin = kin

    def apply(self, command, state, q_target, dt) -> Result:
        raise NotImplementedError("M6: CRANE mode")
