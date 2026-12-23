"""Backend: what the control loop needs from an arm. The simulation and the real arm both fit it,
so the loop does not know which one it drives.

Today: sim.SimTwin and arm.bridge.ArmBridge do these jobs under other names. M2 gives the simulation
this shape, M5 the real arm (behind the bridge, which stays the only writer).
"""
from typing import Protocol

import numpy as np


class Backend(Protocol):
    def read(self) -> np.ndarray | None:
        """Measured joint angles (6,), rad, or None if the arm did not answer."""
        ...

    def send(self, q_target, dt) -> np.ndarray | None:
        """Move toward the target within the safety limits. Returns the goal that was really sent."""
        ...

    def hold(self) -> None:
        """Stop here."""
        ...

    def close(self) -> None: ...
