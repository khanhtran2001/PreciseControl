"""The two things that travel between modules besides Commands. rad and m everywhere; only screens
convert to degrees and mm.
"""
from dataclasses import dataclass, field

import numpy as np

COORDS = ("JOINT", "WORLD", "TOOL", "USER", "CRANE")
LOCKS = ("FREE", "X ONLY", "Y ONLY", "Z ONLY", "XY PLANE")
OVERRIDES = ("VFINE", "FINE", "1%", "5%", "10%", "25%", "50%", "100%")   # proposed ladder


@dataclass
class JogState:
    """Everything the operator has chosen. Only the control core changes it; others read it."""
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
class RobotState:
    """One tick, as seen from outside. If a number is on a screen or in a log, it comes from here.
    Every tick makes a new one, so an observer may keep it and nobody can change it by accident."""
    t: float = 0.0
    arm: str = "sim"                        # sim | real-readonly | real-armed
    connection: str = "DISCONNECTED"
    connection_reason: str = ""

    q_measured: np.ndarray | None = None    # where the arm is (6,)
    q_target: np.ndarray | None = None      # where control wants it
    q_goal: np.ndarray | None = None        # what the safety layer really sent
    tcp_measured: np.ndarray | None = None  # x, y, z, pitch
    tcp_target: np.ndarray | None = None

    jog: JogState = field(default_factory=JogState)
    inputs: dict = field(default_factory=dict)   # name -> connected?
    last_command: str = ""
    refused: str = ""                       # why the last command was refused, or ""
    why_idle: str = ""                      # the single reason it isn't moving, or ""
    events: tuple = ()                      # (t, text), newest last
