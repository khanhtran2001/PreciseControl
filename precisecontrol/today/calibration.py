"""Today's calibration for the armed path (LeRobot file, 4095 counts per turn).

The twin already uses arm/calib.py (TwinCalibration, 4096, measured signs). This one goes away
when the bridge switches to TwinCalibration (task T4.1).

    arm joints:  q = sign * (counts - (range_min + range_max) / 2) * 2*pi / 4095
    gripper:     counts range_min..range_max  <->  model gripper range, linearly
"""
import json
import os

import numpy as np

from ..config import JOINTS

CAL_PATH = os.path.expanduser(
    "~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json")
COUNTS_PER_REV = 4095
COUNT_MARGIN = 20                    # counts kept inside the calibrated range (~1.8 deg)


class Calibration:
    def __init__(self, cal, sim_lo, sim_hi, signs=None, zero="A"):
        """zero: "A" = middle of the calibrated range (LeRobot degrees mode, matches the
        new-calib model), "B" = 2047 for every joint. so101lab's FK check decides which."""
        self.cal = cal
        self.mn = np.array([cal[j]["range_min"] for j in JOINTS], float)
        self.mx = np.array([cal[j]["range_max"] for j in JOINTS], float)
        if zero == "A":
            self.mid = (self.mn + self.mx) / 2
        elif zero == "B":
            self.mid = np.full(6, 2047.0)
        else:
            raise ValueError(f"zero convention must be A or B, not {zero!r}")
        self.sign = np.ones(6) if signs is None else np.asarray(signs, float)
        self.g_lo, self.g_hi = float(sim_lo[5]), float(sim_hi[5])

    @classmethod
    def load(cls, path, sim_lo, sim_hi, signs=None, zero="A"):
        with open(path) as f:
            return cls(json.load(f), sim_lo, sim_hi, signs, zero)

    def to_rad(self, counts):
        c = np.asarray(counts, float)
        q = self.sign * (c - self.mid) * 2 * np.pi / COUNTS_PER_REV
        f = (c[5] - self.mn[5]) / (self.mx[5] - self.mn[5])
        q[5] = self.g_lo + f * (self.g_hi - self.g_lo)
        return q

    def to_counts(self, q):
        q = np.asarray(q, float)
        c = self.mid + self.sign * q * COUNTS_PER_REV / (2 * np.pi)
        f = (q[5] - self.g_lo) / (self.g_hi - self.g_lo)
        c[5] = self.mn[5] + f * (self.mx[5] - self.mn[5])
        return np.clip(c, self.mn + COUNT_MARGIN, self.mx - COUNT_MARGIN)
