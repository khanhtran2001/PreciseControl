"""WORLD, TOOL and USER: the tool moves along straight axes. Plugs into contracts.ports.Mode.

One algorithm, three frames. YOURS TO WRITE (M4 WORLD, M6 TOOL and USER). The idea, step by step:
  1. begin(): remember the reference pose
  2. move(): a small amount along one axis of the frame
  3. the frame's rotation turns it into base coordinates
  4. add it to the reference pose. Keep that pose, don't re-measure it: re-measuring every 1 mm step
     let X slip 0.4 mm over 100 mm of Z; keeping it, 0.004 mm (today's IK, 2026-12-25)
  5. inverse kinematics gives the joint target; if it can't get there, refuse and stay
Today's version (WORLD only) to compare with afterwards: today/jog.py, _jog_cart.
"""


class CartesianMode:
    axes = {"X": "m", "Y": "m", "Z": "m", "P": "rad", "R": "rad"}   # P pitch, R wrist roll

    def __init__(self, name, kin, frame):
        self.name = name               # WORLD, TOOL or USER
        self.kin = kin                 # contracts.ports.Kinematics
        self.frame = frame             # frame(q) -> 3x3 rotation, frame axes in base coordinates

    def begin(self, q_target):
        raise NotImplementedError(f"M4/M6: {self.name} mode")

    def move(self, axis, amount, q_target):
        raise NotImplementedError(f"M4/M6: {self.name} mode")
