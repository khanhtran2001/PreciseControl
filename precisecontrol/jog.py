"""Jog logic, like the teach pendant of an industrial arm.

Pure logic: it reads a PadState and returns a 6-joint target (rad). No hardware, no viewer,
so the same code drives the simulation and the real arm and is tested without either.

Controls (Xbox names; on a DualSense A=Cross, B=Circle, X=Square, Y=Triangle):

    RB (hold)         deadman / enable. Nothing moves unless it is held.
    Left stick Y      jog the selected joint
    D-pad left/right  select joint J1..J5
    RT / LT           open / close gripper
    LB                speed preset: coarse -> fine -> ultra-fine
    B                 position lock on/off (freeze every joint where it is)
    A (with RB)       go to the home pose
    Back              E-STOP (hold position); Start clears it
"""
from dataclasses import dataclass

import numpy as np

from .config import ARM, DEFAULT_SPEED, GRIPPER_SPEED, SHORT, SPEEDS
from .gamepad import Edges, deadzone

JOINT_MODE = "joint"
LIMIT_MARGIN = np.deg2rad(2.0)  # stay this far inside the model joint limits


@dataclass
class JogStatus:
    mode: str
    joint: int
    joint_name: str
    speed: str
    enabled: bool
    deadman: bool
    position_lock: bool
    estop: bool
    homing: bool
    moving: bool
    message: str


class Jogger:
    def __init__(self, lo, hi, q0, home=None):
        self.lo = np.asarray(lo, float) + LIMIT_MARGIN
        self.hi = np.asarray(hi, float) - LIMIT_MARGIN
        self.target = np.clip(np.asarray(q0, float), self.lo, self.hi)
        self.home = np.zeros(6) if home is None else np.asarray(home, float)
        self.mode = JOINT_MODE
        self.joint = 1  # start on the shoulder lift: the obvious "up/down" joint
        self.speed = DEFAULT_SPEED
        self.position_lock = False
        self.estop = False
        self.homing = False
        self.deadman = False
        self.moving = False
        self.message = "Hold RB to move"
        self.edges = Edges()

    # ------------------------------------------------------------------------------------
    def update(self, pad, dt):
        """Advance one control tick. Returns the new 6-joint target (rad)."""
        pressed = self.edges.update(pad)
        self.deadman = pad.held("rb") and pad.connected
        self._buttons(pressed)

        self.moving = False
        if not pad.connected:
            self.message = "Controller disconnected: holding position"
            return self.target.copy()
        if self.estop:
            self.message = "E-STOP: press Start to clear"
            return self.target.copy()
        if not self.deadman:
            self.homing = False
            return self.target.copy()
        if self.homing:
            self._home_step(dt)
            return self.target.copy()

        new = self.target.copy()
        # gripper works even with position lock on: you usually lock the arm to grasp
        g = (pad.rt - pad.lt) * GRIPPER_SPEED * dt
        new[5] += g
        if not self.position_lock:
            new = self._jog(pad, dt, new)
        new = np.clip(new, self.lo, self.hi)
        self.moving = bool(np.any(np.abs(new - self.target) > 1e-9))
        self.target = new
        return self.target.copy()

    def _buttons(self, pressed):
        if "back" in pressed:
            self.estop, self.homing = True, False
        if "start" in pressed and self.estop:
            self.estop = False
            self.message = "E-STOP cleared"
        if "lb" in pressed:
            self.speed = (self.speed + 1) % len(SPEEDS)
            self.message = f"Speed: {SPEEDS[self.speed]['name']}"
        if "b" in pressed:
            self.position_lock = not self.position_lock
            self.message = "Position LOCKED" if self.position_lock else "Position unlocked"
        if "a" in pressed and self.deadman and not self.estop:
            self.homing = True
            self.message = "Going home (keep holding RB)"
        if self.mode == JOINT_MODE:
            if "right" in pressed:
                self.joint = min(self.joint + 1, len(ARM) - 1)
                self.message = f"Selected {SHORT[ARM[self.joint]]}"
            if "left" in pressed:
                self.joint = max(self.joint - 1, 0)
                self.message = f"Selected {SHORT[ARM[self.joint]]}"

    def _jog(self, pad, dt, new):
        v = deadzone(pad.ly) * SPEEDS[self.speed]["joint"]
        new[self.joint] += v * dt
        return new

    def _home_step(self, dt):
        step = SPEEDS[0]["joint"] * dt
        d = np.clip(self.home - self.target, -step, step)
        self.target = np.clip(self.target + d, self.lo, self.hi)
        self.moving = bool(np.any(np.abs(d) > 1e-9))
        if not self.moving:
            self.homing = False
            self.message = "At home"

    def sync_to(self, q):
        """Re-anchor the target on a measured pose (after an e-stop, or when the real arm
        was moved by hand), so the next jog starts from where the arm really is."""
        self.target = np.clip(np.asarray(q, float), self.lo, self.hi)

    def status(self):
        return JogStatus(
            mode=self.mode, joint=self.joint, joint_name=SHORT[ARM[self.joint]],
            speed=SPEEDS[self.speed]["name"],
            enabled=self.deadman and not self.estop and not self.position_lock,
            deadman=self.deadman, position_lock=self.position_lock, estop=self.estop,
            homing=self.homing, moving=self.moving, message=self.message)
