"""WORLD, TOOL and USER: the tool moves along straight axes. One algorithm, three frames.

STAND-IN (trial, WORLD only): today's maths from today/jog.py, so the demo runs. YOURS TO WRITE
in M4 (WORLD) and M6 (TOOL, USER). The idea, step by step:
  1. the command gives a small move along one axis of the frame
  2. the axis lock removes what is locked
  3. the frame's rotation turns it into base coordinates
  4. add it to the reference pose (kept, not re-measured, so a locked axis stays exact)
  5. inverse kinematics gives the joint target; if it can't get there, refuse and stay
"""
import numpy as np

from ..core.state import LEVELS
from .base import Result

FREE = {"FREE": "XYZ", "X ONLY": "X", "Y ONLY": "Y", "Z ONLY": "Z", "XY PLANE": "XY"}
IK_TOL = 5e-4               # m: further off than this = out of reach (today's value)
PITCH_TOL = np.deg2rad(1.0)
ROLL = 4


class CartesianMode:
    axes = ("X", "Y", "Z", "P", "R")   # P = tool pitch, R = wrist roll; yaw needs a 6th joint

    def __init__(self, name, kin, frame):
        self.name = name               # WORLD, TOOL or USER
        self.kin = kin                 # kinematics.Kinematics, with the jog's joint limits
        self.frame = frame             # frame(q) -> 3x3 rotation, frame axes in base coordinates
        self._ref = None               # reference pose (x, y, z, pitch)
        self._q = None                 # the target that reference belongs to

    def apply(self, command, state, q_target, dt) -> Result:
        axis, v = command.args["axis"], command.args["value"]
        step = command.args["how"] == "step"
        level = LEVELS[state.override]
        if axis in "XYZ" and axis not in FREE[state.lock]:
            return Result(refused=f"{axis} is locked ({state.lock})")
        turn = v * (level.joint_step if step else level.rot * dt)
        if axis == "R":
            q = q_target.copy()
            q[ROLL] = np.clip(q[ROLL] + turn, self.kin.lo[ROLL], self.kin.hi[ROLL])
            return Result(q) if q[ROLL] != q_target[ROLL] or not v else Result(refused="J5 is at its limit")

        if self._q is None or not np.array_equal(self._q, q_target[:4]):
            self._ref = self.kin.pose(q_target)      # something else moved the arm: start from there
        want = self._ref.copy()
        if axis == "P":
            want[3] += turn
        else:
            d = np.zeros(3)
            d["XYZ".index(axis)] = v * (level.cart_step if step else level.cart * dt)
            want[:3] += self.frame(q_target) @ d
        q, pos_err, pitch_err = self.kin.ik(want, q_target)
        if pos_err > IK_TOL or (axis == "P" and pitch_err > PITCH_TOL):
            return Result(refused=f"out of reach along {axis}")
        if pitch_err > PITCH_TOL:
            want[3] = self.kin.pose(q)[3]            # keep the position exact, accept the pitch
        self._ref, self._q = want, q[:4].copy()
        return Result(q)
