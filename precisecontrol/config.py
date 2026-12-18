"""Shared constants: joint names, model path, speed presets."""
import os

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM = JOINTS[:5]
SHORT = {"shoulder_pan": "J1 pan", "shoulder_lift": "J2 lift", "elbow_flex": "J3 elbow",
         "wrist_flex": "J4 wrist pitch", "wrist_roll": "J5 wrist roll", "gripper": "Gripper"}

# The MuJoCo SO101 model from SO_ARM101_Simu (the "new calibration": zero = middle of range).
DEFAULT_MODEL = os.environ.get(
    "PRECISE_MODEL", os.path.expanduser("~/Projects/SO_ARM101_Simu/SO101/scene.xml"))

# Speed presets, like the speed override on an industrial pendant.
# joint: rad/s at full stick, cart: m/s at full stick, rot: rad/s for wrist in Cartesian mode.
SPEEDS = [
    {"name": "coarse", "grip": 1.0, "joint": 0.60, "cart": 0.060, "rot": 0.80},
    {"name": "fine", "grip": 0.4, "joint": 0.15, "cart": 0.010, "rot": 0.20},
    {"name": "ultra-fine", "grip": 0.12, "joint": 0.03, "cart": 0.002, "rot": 0.05},
    # incremental: one flick of a stick = one fixed step, then stop
    {"name": "step", "step": True, "grip": 0.12, "joint": 0.0, "cart": 0.0, "rot": 0.0,
     "joint_step": 0.008727, "cart_step": 0.001, "rot_step": 0.008727},  # 0.5 deg, 1 mm, 0.5 deg
]
DEFAULT_SPEED = 1  # start in "fine": safer than coarse, still useful

GRIPPER_SPEED = 1.5  # rad/s at full trigger, times the preset's "grip" factor
# (cheap pads have on/off L2/R2, so the preset is what makes the gripper fine)
DEADZONE = 0.12      # stick deadzone (fraction of full scale)
CONTROL_HZ = 100
