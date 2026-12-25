"""The sockets. A module plugs in by having these methods; it does not import or inherit anything
from the module on the other side. tests/contract_checks.py checks a module against its socket.

All angles rad, lengths m, times s. Joint vectors are (6,) in the order of config.JOINTS.
"""
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from .commands import Command
from .state import JogState, RobotState


class Input(Protocol):
    """A device that asks for things: pad, screen, later keyboard or failure detector."""
    name: str
    connected: bool

    def poll(self, jog: JogState) -> list[Command]:
        """Commands since the last tick. Must not wait. `jog` is only read (e.g. which axis does the
        stick mean now). Not connected = no moves, and the deadman is released."""
        ...


@dataclass(frozen=True)
class Result:
    """Answer to a request: a new target, or the reason it was refused. Both empty = accepted,
    nothing to move."""
    q: np.ndarray | None = None
    refused: str = ""


class Mode(Protocol):
    """One way of moving. Pure maths."""
    name: str
    axes: dict                    # axis name -> "rad" or "m", the unit of `amount`

    def begin(self, q_target) -> None:
        """Start from this target: the mode was just selected, or something else moved the arm."""
        ...

    def move(self, axis: str, amount: float, q_target) -> Result:
        """Move by a small amount along one axis. Speed, step size, deadman and axis lock are already
        dealt with. Returns a new array; never changes q_target."""
        ...


class Kinematics(Protocol):
    """Joint angles <-> tool pose (x, y, z, pitch)."""
    lo: np.ndarray
    hi: np.ndarray

    def pose(self, q) -> np.ndarray: ...

    def ik(self, target, q0) -> tuple:
        """(q, position error in m, pitch error in rad). Closest solution to q0."""
        ...

    def rotation(self, q) -> np.ndarray:
        """3x3: the tool's axes, as columns, in base coordinates."""
        ...


class Control(Protocol):
    """The core: decides what is allowed, holds the choices and the target."""
    jog: JogState
    q_target: np.ndarray

    def tick(self, dt) -> None:
        """Once per cycle, before the commands (e.g. to notice that a jog has ended)."""
        ...

    def handle(self, command: Command, dt) -> Result: ...

    def sync_to(self, q) -> None:
        """Restart the target from a measured pose."""
        ...

    def why_idle(self) -> str: ...


class Arm(Protocol):
    """Something with six joints: the simulation, the real motors, a fake in a test. Speaks radians;
    counts and calibration stay inside."""
    kind: str                     # sim | real-readonly | real-armed

    def read(self) -> np.ndarray | None:
        """Measured joint angles, or None if it did not answer. Never raises."""
        ...

    def send(self, q_goal, dt) -> None:
        """Go to q_goal. Only a Safety may call this."""
        ...

    def status(self) -> tuple:
        """(connection state, one-line reason)."""
        ...

    def close(self) -> None: ...


@dataclass(frozen=True)
class Driven:
    q_goal: np.ndarray | None = None   # what was sent; None = nothing was sent
    fault: str = ""                    # why it stopped, or ""


class Safety(Protocol):
    """Wraps one Arm. The rest of the program only ever holds the Safety, never the Arm."""

    def read(self) -> np.ndarray | None: ...

    def drive(self, q_target, dt) -> Driven:
        """Toward the target, within every limit."""
        ...

    def hold(self, dt) -> Driven:
        """Stop where the arm is now. Called every tick while stopped: keep the first pose, or the arm
        would sag a little each time."""
        ...

    def status(self) -> tuple: ...

    @property
    def kind(self) -> str: ...

    def close(self) -> None: ...


class Observer(Protocol):
    """Something that watches: screen, 3D twin, run log, later a failure detector."""

    def update(self, state: RobotState) -> None:
        """Called every tick from the control loop, so return fast: copy what you need and leave."""
        ...

    def close(self) -> None: ...
