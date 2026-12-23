"""Direction check: which way does each motor count when a joint moves the known way?

STAND-IN (trial). YOURS TO WRITE in T1.5: `judge`. The idea: you move one joint the way the model
calls positive; if the counts went down, that motor is mounted the other way round (sign -1). And if
a different motor moved, the IDs or cables are mixed up.
"""
from dataclasses import dataclass

import numpy as np

MIN_MOVE = 80     # counts (~7 deg): less than this is not a clear move   (T1.5 spec)
OTHER_MOVE = 40   # counts (~3.5 deg): another motor moving this much is suspicious (T1.5 spec)

INSTRUCTIONS = (  # each one makes the MODEL angle increase, from the L pose (T1.5 spec)
    "Turn the whole arm to ITS RIGHT (clockwise seen from above)",
    "Lean the upper arm FORWARD",
    "Bend the elbow so the gripper goes DOWN",
    "Tilt the gripper tip DOWN",
    "Roll the gripper so the moving jaw goes LEFT (counter-clockwise seen from behind)",
)


@dataclass
class Verdict:
    ok: bool
    sign: int = 0
    text: str = ""


def moved_wrong(before, now, joint):
    """Per motor: True if it moved although you were asked to move only `joint`."""
    wrong = np.abs(np.asarray(now) - np.asarray(before)) > OTHER_MOVE
    wrong[joint] = False
    return wrong


def judge(before, after, joint):
    """Counts before and after the move of `joint` (0..4) -> Verdict."""
    d = np.asarray(after, float) - np.asarray(before, float)
    others = [i + 1 for i in np.flatnonzero(moved_wrong(before, after, joint))]
    me = joint + 1
    if abs(d[joint]) < MIN_MOVE:
        if others:
            return Verdict(False, text=f"Motor {me} did not move, but motor {', '.join(map(str, others))} did. "
                                       "Two motor IDs or cables may be swapped.")
        return Verdict(False, text=f"Motor {me} moved only {abs(d[joint]):.0f} counts. Move it further, about 20 to 30 degrees.")
    if others:
        return Verdict(False, text=f"Motor {', '.join(map(str, others))} moved too. Move only the asked joint, then check again.")
    sign = 1 if d[joint] > 0 else -1
    return Verdict(True, sign, f"Motor {me}: {d[joint]:+.0f} counts, so its sign is {sign:+d}"
                               + ("." if sign > 0 else ": it is mounted the other way round, now corrected."))
