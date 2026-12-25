"""Twin calibration: servo counts <-> model joint angles, one rule for every joint.

    q_model = sign * (counts - zero) * 2*pi/4096 + offset
    counts  = zero + sign * (q_model - offset) * 4096/(2*pi), clipped to the calibrated range

Per joint (order from config.JOINTS): zero (counts), sign (+1/-1), offset (rad), and the
calibrated range_min/range_max (counts, from the LeRobot calibration file).

Defaults come from the LeRobot file (`from_lerobot`); the guided twin check (T1.5) measures
sign and zero on the real arm and saves them to ~/.config/precisecontrol/twin_calibration.json,
which `load` prefers when it exists.

Pure: numpy + json only, no hardware.
"""
import datetime
import json
import os

import numpy as np

from ..config import JOINTS

COUNTS_PER_REV = 4096
RAD_PER_COUNT = 2 * np.pi / COUNTS_PER_REV
RANGE_MARGIN = 20            # counts kept inside the calibrated range (~1.8 deg)
GRIPPER_CLOSED = -0.17453    # model gripper lower limit (rad): jaws closed
B_ZERO = 2047.0              # convention "B": servo mid-count is the model zero

TWIN_PATH = os.path.expanduser("~/.config/precisecontrol/twin_calibration.json")
LEROBOT_PATH = os.path.expanduser(
    "~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json")
RULE = "q_model = sign * (counts - zero) * 2*pi/4096 + offset"


class TwinCalibration:
    def __init__(self, zero, sign, offset, range_min, range_max, source="manual", notes=None):
        self.zero = np.asarray(zero, float).copy()
        self.sign = np.asarray(sign, float).copy()
        self.offset = np.asarray(offset, float).copy()
        self.range_min = np.asarray(range_min, float).copy()
        self.range_max = np.asarray(range_max, float).copy()
        for name, a in (("zero", self.zero), ("sign", self.sign), ("offset", self.offset),
                        ("range_min", self.range_min), ("range_max", self.range_max)):
            if a.shape != (len(JOINTS),):
                raise ValueError(f"{name} must have {len(JOINTS)} values, got shape {a.shape}")
        if not np.all(np.abs(self.sign) == 1):
            raise ValueError(f"sign must be +1 or -1 per joint, got {self.sign.tolist()}")
        if np.any(self.range_max - self.range_min <= 2 * RANGE_MARGIN):
            raise ValueError("every calibrated range must be wider than twice the margin")
        self.source = source      # where it came from, shown on screens
        self.notes = notes or {}

    # --- conversion -------------------------------------------------------------------------
    def to_rad(self, counts):
        c = np.asarray(counts, float)
        return self.sign * (c - self.zero) * RAD_PER_COUNT + self.offset

    def to_counts(self, q):
        """Model angles (rad) -> servo counts, never outside the calibrated range (minus margin)."""
        q = np.asarray(q, float)
        c = self.zero + self.sign * (q - self.offset) / RAD_PER_COUNT
        return np.clip(c, self.range_min + RANGE_MARGIN, self.range_max - RANGE_MARGIN)

    def model_range(self):
        """Calibrated count range in model radians: (lo, hi), each (6,), lo <= hi."""
        a, b = self.to_rad(self.range_min), self.to_rad(self.range_max)
        return np.minimum(a, b), np.maximum(a, b)

    # --- construction -----------------------------------------------------------------------
    @classmethod
    def from_lerobot(cls, cal, convention="A", source="LeRobot"):
        """Defaults from a LeRobot calibration dict ({joint: {range_min, range_max, ...}})."""
        mn = np.array([cal[j]["range_min"] for j in JOINTS], float)
        mx = np.array([cal[j]["range_max"] for j in JOINTS], float)
        if convention == "A":
            zero = (mn + mx) / 2
        elif convention == "B":
            zero = np.full(len(JOINTS), B_ZERO)
        else:
            raise ValueError(f"convention must be 'A' or 'B', not {convention!r}")
        offset = np.zeros(len(JOINTS))
        g = JOINTS.index("gripper")
        zero[g] = mn[g]                  # jaws closed at range_min ...
        offset[g] = GRIPPER_CLOSED       # ... which is the model's closed limit
        return cls(zero, np.ones(len(JOINTS)), offset, mn, mx,
                       source=f"{source} (convention {convention})")

    @classmethod
    def load(cls, twin_path=TWIN_PATH, lerobot_path=LEROBOT_PATH, ignore_saved=False):
        """The saved twin calibration if it exists (and not ignore_saved), else LeRobot defaults."""
        if twin_path and not ignore_saved and os.path.exists(twin_path):
            return cls.from_file(twin_path)
        if not os.path.exists(lerobot_path):
            raise FileNotFoundError(
                f"no twin calibration ({twin_path}) and no LeRobot calibration ({lerobot_path})")
        with open(lerobot_path) as f:
            return cls.from_lerobot(json.load(f), source=f"LeRobot {lerobot_path}")

    @classmethod
    def from_file(cls, path):
        with open(path) as f:
            d = json.load(f)
        js = d["joints"]
        get = lambda k: [js[j][k] for j in JOINTS]  # noqa: E731
        when = d.get("date", "?")
        return cls(get("zero"), get("sign"), get("offset"), get("range_min"),
                       get("range_max"), source=f"twin check {when} ({path})",
                       notes=d.get("notes") or {})

    def to_dict(self, notes=None):
        return {
            "rule": RULE,
            "units": {"zero": "counts", "offset": "rad", "range": "counts"},
            "date": datetime.datetime.now().isoformat(timespec="seconds"),
            "notes": notes if notes is not None else self.notes,
            "joints": {j: {"zero": float(self.zero[i]), "sign": int(self.sign[i]),
                           "offset": float(self.offset[i]),
                           "range_min": float(self.range_min[i]),
                           "range_max": float(self.range_max[i])}
                       for i, j in enumerate(JOINTS)},
        }

    def save(self, path=TWIN_PATH, notes=None):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.to_dict(notes), f, indent=2)
        os.replace(tmp, path)
        return path

    def copy(self):
        return TwinCalibration(self.zero, self.sign, self.offset, self.range_min,
                               self.range_max, self.source, dict(self.notes))
