"""Servo counts <-> MuJoCo joint angles: the real-to-sim match.

Every joint, gripper included, uses the same rule:

    q_model = sign * (counts - zero) * 2*pi / 4096 + offset

  zero    servo counts at which the model angle is `offset`
  sign    +1 if counts and the model angle grow together, else -1
  offset  0 for the arm joints (their zero is the model's zero pose); for the gripper, the
          model's "closed" angle, with `zero` = the counts when the gripper is closed

The model's zero pose (so101_new_calib.xml) is the "L" pose: upper arm straight up, forearm
horizontal pointing forward, gripper straight in line with the forearm, jaw on top.

Where the numbers come from:
  1. Default, from the LeRobot calibration file: zero = middle of each calibrated range
     ("convention A", which is what so101_new_calib was made for), sign = +1, gripper zero = range_min.
  2. Measured by `python -m precisecontrol.twin check`: signs from moving each joint by hand,
     zeros from holding the arm in the L pose, and the gripper's closed counts. Saved to
     twin_calibration.json, which is used from then on.
"""
import json
import os
from datetime import datetime

import numpy as np

from .config import JOINTS

COUNTS_PER_REV = 4096
RAD_PER_COUNT = 2 * np.pi / COUNTS_PER_REV
LEROBOT_CAL = os.path.expanduser(
    "~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json")
TWIN_CAL = os.path.expanduser("~/.config/precisecontrol/twin_calibration.json")
GRIPPER_CLOSED_RAD = -0.17453  # the model's gripper lower limit = jaws closed
COUNT_MARGIN = 20               # goals stay this far inside the calibrated range


class TwinCalibration:
    def __init__(self, zero, sign, offset, mn, mx, source="", notes=None):
        self.zero = np.asarray(zero, float)
        self.sign = np.asarray(sign, float)
        self.offset = np.asarray(offset, float)
        self.mn = np.asarray(mn, float)  # calibrated count range (servo-side limits)
        self.mx = np.asarray(mx, float)
        self.source = source
        self.notes = notes or {}

    # --- construction ----------------------------------------------------------------------
    @classmethod
    def from_lerobot(cls, cal, convention="A"):
        mn = np.array([cal[j]["range_min"] for j in JOINTS], float)
        mx = np.array([cal[j]["range_max"] for j in JOINTS], float)
        if convention == "A":
            zero = (mn + mx) / 2
        elif convention == "B":
            zero = np.full(6, 2047.0)
        else:
            raise ValueError(f"convention must be A or B, not {convention!r}")
        zero[5] = mn[5]  # gripper: closed end of its range
        offset = np.zeros(6)
        offset[5] = GRIPPER_CLOSED_RAD
        return cls(zero, np.ones(6), offset, mn, mx, source=f"lerobot calibration, convention {convention}")

    @classmethod
    def load(cls, twin_path=TWIN_CAL, lerobot_path=LEROBOT_CAL, convention="A"):
        """The measured twin calibration if there is one, else the LeRobot default."""
        if twin_path and os.path.exists(twin_path):
            with open(twin_path) as f:
                d = json.load(f)
            j = d["joints"]
            return cls([j[n]["zero"] for n in JOINTS], [j[n]["sign"] for n in JOINTS],
                       [j[n]["offset"] for n in JOINTS], [j[n]["range_min"] for n in JOINTS],
                       [j[n]["range_max"] for n in JOINTS], source=f"{twin_path} ({d.get('date', '')})",
                       notes=d.get("notes", {}))
        with open(lerobot_path) as f:
            return cls.from_lerobot(json.load(f), convention)

    def save(self, path=TWIN_CAL, notes=None):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        d = {"date": datetime.now().isoformat(timespec="seconds"),
             "rule": "q_model = sign * (counts - zero) * 2*pi/4096 + offset",
             "notes": notes or self.notes,
             "joints": {n: {"zero": float(self.zero[i]), "sign": int(self.sign[i]),
                            "offset": float(self.offset[i]), "range_min": float(self.mn[i]),
                            "range_max": float(self.mx[i])} for i, n in enumerate(JOINTS)}}
        with open(path, "w") as f:
            json.dump(d, f, indent=2)
        return path

    # --- conversion ------------------------------------------------------------------------
    def to_rad(self, counts):
        return self.sign * (np.asarray(counts, float) - self.zero) * RAD_PER_COUNT + self.offset

    def to_counts(self, q):
        c = self.zero + self.sign * (np.asarray(q, float) - self.offset) / RAD_PER_COUNT
        return np.clip(c, self.mn + COUNT_MARGIN, self.mx - COUNT_MARGIN)

    def model_range(self):
        """The calibrated count range expressed as model angles (lo, hi), per joint."""
        a, b = self.to_rad(self.mn), self.to_rad(self.mx)
        return np.minimum(a, b), np.maximum(a, b)
