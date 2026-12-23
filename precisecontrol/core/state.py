"""JogState: everything the operator has chosen. Only ControlCore changes it."""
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
