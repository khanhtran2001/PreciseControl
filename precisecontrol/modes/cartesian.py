"""WORLD, TOOL and USER: the tool moves along straight axes. One algorithm, three frames.

YOURS TO WRITE (M4 WORLD, M6 TOOL and USER). The idea, step by step:
  1. the command gives a small move along one axis of the frame
  2. the axis lock removes what is locked
  3. the frame's rotation turns it into base coordinates
  4. add it to the reference pose (kept, not re-measured, so a locked axis stays exact)
  5. inverse kinematics gives the joint target; if it can't get there, refuse and stay
Today's version (WORLD only) to compare with afterwards: today/jog.py, _jog_cart.
"""
from .base import Result


class CartesianMode:
    axes = ("X", "Y", "Z", "P", "R")   # P = tool pitch, R = wrist roll; yaw needs a 6th joint

    def __init__(self, name, kin, frame):
        self.name = name               # WORLD, TOOL or USER
        self.kin = kin                 # kinematics.Kinematics
        self.frame = frame             # frame(q) -> 3x3 rotation, frame axes in base coordinates

    def apply(self, command, state, q_target, dt) -> Result:
        raise NotImplementedError(f"M4/M6: {self.name} mode")
