"""CRANE: turn, reach and height, like a crane. Plugs into contracts.ports.Mode.

YOURS TO WRITE (M6). The idea: change one of (angle, radius, height), then inverse kinematics.
"""


class CraneMode:
    name = "CRANE"
    axes = {"TURN": "rad", "REACH": "m", "HEIGHT": "m"}

    def __init__(self, kin):
        self.kin = kin

    def begin(self, q_target):
        raise NotImplementedError("M6: CRANE mode")

    def move(self, axis, amount, q_target):
        raise NotImplementedError("M6: CRANE mode")
