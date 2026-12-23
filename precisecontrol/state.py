"""RobotState: the one snapshot that every screen and the log read (docs/PLAN.md section 9).

If a number is on a screen, it comes from here. rad and m; the UI converts to deg and mm.
"""
from dataclasses import dataclass, field

import numpy as np

from .core.state import JogState


@dataclass
class RobotState:
    t: float = 0.0
    backend: str = "sim"                    # sim | real-readonly | real-armed
    connection: str = "DISCONNECTED"        # arm.connection states, plus ARMED
    connection_reason: str = ""
    profile: str = ""
    calibration: str = ""                   # where it came from, and when

    counts: np.ndarray | None = None        # raw servo counts (6,)
    q_measured: np.ndarray | None = None    # where the arm is
    q_target: np.ndarray | None = None      # where control wants it
    q_goal: np.ndarray | None = None        # what the safety bridge really sent
    tcp_measured: np.ndarray | None = None  # x, y, z, pitch
    tcp_target: np.ndarray | None = None

    jog: JogState = field(default_factory=JogState)
    owner: str | None = None                # which input drives now
    inputs: dict = field(default_factory=dict)   # name -> connected?
    last_command: str = ""
    refused: str = ""                       # why the last command was refused, or ""
    why_idle: str = ""                      # the single reason it isn't moving, or ""
    events: list = field(default_factory=list)
