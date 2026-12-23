"""10. Arm profile: everything specific to one arm, in one file (precisecontrol/profiles/*.json).

Another arm = another JSON file. Until M1 moves them here, config.py still holds the joint names;
tests/test_skeleton.py checks that the two agree.
"""
import json
import os
from dataclasses import dataclass

DIR = os.path.join(os.path.dirname(__file__), "profiles")


@dataclass(frozen=True)
class ArmProfile:
    name: str
    model: str                 # MuJoCo scene.xml
    joints: tuple              # model joint names, base to gripper
    labels: tuple              # what the screens call them
    servo_ids: tuple
    calibration: str           # LeRobot calibration file
    twin_calibration: str      # measured by the twin check, preferred when it exists
    tool_site: str             # model site used as the tool point
    home: tuple                # rad
    coords: tuple              # the modes this arm supports

    @classmethod
    def load(cls, name="so101"):
        with open(os.path.join(DIR, f"{name}.json")) as f:
            d = json.load(f)
        d = {k: tuple(v) if isinstance(v, list) else v for k, v in d.items()}
        for k in ("model", "calibration", "twin_calibration"):
            d[k] = os.path.expanduser(d[k])
        p = cls(**d)
        n = len(p.joints)
        if not (len(p.labels) == len(p.servo_ids) == len(p.home) == n):
            raise ValueError(f"profile {name}: joints, labels, servo_ids and home must have equal length")
        return p
