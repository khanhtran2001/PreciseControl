"""What every mode looks like. A mode is pure maths: no pad, no screen, no motors."""
from dataclasses import dataclass
from typing import Protocol

import numpy as np


@dataclass
class Result:
    q: np.ndarray | None = None   # the new joint target (6,), rad; None = unchanged
    refused: str = ""             # why it did not move, in words for the screen


class Mode(Protocol):
    name: str
    axes: tuple                   # the axis names a "jog" command may use in this mode

    def apply(self, command, state, q_target, dt) -> Result:
        """One "jog" command -> the new target. Never changes state or q_target in place."""
        ...
