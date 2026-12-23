"""JogState: everything the operator has chosen. Only ControlCore changes it."""
import math
from dataclasses import dataclass

COORDS = ("JOINT", "WORLD", "TOOL", "USER", "CRANE")
LOCKS = ("FREE", "X ONLY", "Y ONLY", "Z ONLY", "XY PLANE")
OVERRIDES = ("VFINE", "FINE", "1%", "5%", "10%", "25%", "50%", "100%")   # proposed ladder


@dataclass
class JogState:
    coord: str = "JOINT"
    user_frame: int = 1
    override: str = "10%"
    lock: str = "FREE"
    joint: int = 1                      # J2: the obvious up/down joint
    stick_centre_pending: bool = False  # after select_joint: the stick must return to centre first
    deadman: bool = False
    position_lock: bool = False
    estop: bool = False


@dataclass(frozen=True)
class Level:
    """One rung of the override ladder. All values are chosen for the trial, to be tuned by feel."""
    joint: float       # rad/s at full stick
    cart: float        # m/s
    rot: float         # rad/s, pitch and roll in Cartesian modes
    grip: float        # rad/s
    joint_step: float  # rad per step (screen button, or one stick flick when the speeds are 0)
    cart_step: float   # m per step


def _level(percent, step_deg, step_mm):
    k = percent / 100      # 100 % = today's "coarse" speeds (config.SPEEDS[0])
    return Level(0.60 * k, 0.060 * k, 0.80 * k, 1.5 * k, math.radians(step_deg), step_mm / 1000)


LEVELS = dict(zip(OVERRIDES, [
    _level(0, 0.05, 0.1), _level(0, 0.25, 0.5),              # VFINE, FINE: steps only
    _level(1, 0.5, 1), _level(5, 0.5, 1), _level(10, 0.5, 1),
    _level(25, 1, 2), _level(50, 2, 5), _level(100, 2, 5)]))  # screen steps never exceed 5 mm / 2 deg
