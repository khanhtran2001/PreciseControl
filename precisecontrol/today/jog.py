"""Jog logic, like the teach pendant of an industrial arm.

Pure logic: it reads a PadState and returns a 6-joint target (rad). No hardware, no viewer,
so the same code drives the simulation and the real arm and is tested without either.

Controls (Xbox names; on a DualSense A=Cross, B=Circle, X=Square, Y=Triangle):

  Always
    RB (hold)         deadman / enable. Nothing moves unless it is held.
    Y                 mode: JOINT <-> CARTESIAN
    LB                speed: coarse -> fine -> ultra-fine -> step
    RT / LT           open / close gripper
    B                 position lock on/off (freeze the arm; gripper still works)
    A (with RB)       go to the home pose
    Back              E-STOP (hold position); Start clears it

  JOINT mode
    Left stick Y      jog the selected joint
    D-pad left/right  select joint J1..J5

  CARTESIAN mode (base frame: X forward, Y left, Z up)
    Left stick        X (up/down on the stick) and Y (left/right)
    Right stick Y     Z: straight up / down
    Right stick X     wrist roll (J5)
    D-pad up/down     tool pitch
    X                 axis lock: FREE -> Z ONLY -> X ONLY -> Y ONLY -> XY PLANE (Z locked)

  STEP speed: every flick of a stick (or D-pad press) moves exactly one increment
  (1 mm, 0.5 deg) and stops, like the incremental mode of a pendant.
"""
from dataclasses import dataclass

import numpy as np

from ..config import ARM, DEFAULT_SPEED, GRIPPER_SPEED, SHORT, SPEEDS
from ..inputs.gamepad import Edges, deadzone

JOINT_MODE, CART_MODE = "joint", "cartesian"
LIMIT_MARGIN = np.deg2rad(2.0)  # stay this far inside the model joint limits

# axis lock presets: which of X, Y, Z may move
LOCKS = [
    ("FREE", (True, True, True)),
    ("Z ONLY", (False, False, True)),
    ("X ONLY", (True, False, False)),
    ("Y ONLY", (False, True, False)),
    ("XY PLANE", (True, True, False)),
]
STEP_FLICK = 0.6  # stick deflection that counts as one flick in step mode
IK_TOL = 5e-4     # m: if the IK can't get closer than this, the point is out of reach


@dataclass
class JogStatus:
    mode: str
    joint: int
    joint_name: str
    speed: str
    lock: str
    enabled: bool
    deadman: bool
    position_lock: bool
    estop: bool
    homing: bool
    moving: bool
    at_limit: bool
    message: str


class Jogger:
    def __init__(self, lo, hi, q0, home=None, kin=None):
        self.lo = np.asarray(lo, float) + LIMIT_MARGIN
        self.hi = np.asarray(hi, float) - LIMIT_MARGIN
        self.target = np.clip(np.asarray(q0, float), self.lo, self.hi)
        self.home = np.zeros(6) if home is None else np.asarray(home, float)
        self.kin = kin
        if kin is not None:  # IK must respect the same (narrower) limits as the jog
            kin.lo, kin.hi = self.lo.copy(), self.hi.copy()
        self.mode = JOINT_MODE
        self.joint = 1  # start on the shoulder lift: the obvious "up/down" joint
        self.speed = DEFAULT_SPEED
        self.lock = 0
        self.position_lock = False
        self.estop = False
        self.homing = False
        self.deadman = False
        self.moving = False
        self.at_limit = False
        self.cart = None  # Cartesian reference (x, y, z, pitch); kept, not re-measured, so locks stay exact
        self.message = "Hold RB to move"
        self.edges = Edges()
        self._flick = {}

    # ------------------------------------------------------------------------------------
    @property
    def step_mode(self):
        return SPEEDS[self.speed].get("step", False)

    def update(self, pad, dt):
        """Advance one control tick. Returns the new 6-joint target (rad)."""
        pressed = self.edges.update(pad)
        flicks = self._flicks(pad)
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
        new[5] += (pad.rt - pad.lt) * GRIPPER_SPEED * SPEEDS[self.speed]["grip"] * dt
        if not self.position_lock:
            if self.mode == JOINT_MODE:
                new = self._jog_joint(pad, dt, new, flicks, pressed)
            else:
                new = self._jog_cart(pad, dt, new, flicks, pressed)
        new = np.clip(new, self.lo, self.hi)
        self.moving = bool(np.any(np.abs(new - self.target) > 1e-9))
        self.target = new
        return self.target.copy()

    # --- buttons ---------------------------------------------------------------------------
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
        if "y" in pressed:
            self.set_mode(CART_MODE if self.mode == JOINT_MODE else JOINT_MODE)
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
        elif "x" in pressed:
            self.lock = (self.lock + 1) % len(LOCKS)
            self.message = f"Axis lock: {LOCKS[self.lock][0]}"

    def set_mode(self, mode):
        if mode == CART_MODE and self.kin is None:
            self.message = "Cartesian mode needs the kinematic model"
            return
        self.mode = mode
        self.cart = None  # re-anchored from the current target on the next Cartesian tick
        self.message = f"Mode: {mode.upper()}"

    def _flicks(self, pad):
        """Rising edges of |stick| > STEP_FLICK, with sign, for step mode."""
        out = {}
        for ax in ("lx", "ly", "rx", "ry"):
            v = getattr(pad, ax)
            now = 1 if v > STEP_FLICK else (-1 if v < -STEP_FLICK else 0)
            if now and self._flick.get(ax, 0) != now:
                out[ax] = now
            self._flick[ax] = now
        return out

    # --- joint jog -------------------------------------------------------------------------
    def _jog_joint(self, pad, dt, new, flicks, pressed):
        sp = SPEEDS[self.speed]
        if self.step_mode:
            new[self.joint] += flicks.get("ly", 0) * sp["joint_step"]
        else:
            new[self.joint] += deadzone(pad.ly) * sp["joint"] * dt
        return new

    # --- Cartesian jog ---------------------------------------------------------------------
    def _jog_cart(self, pad, dt, new, flicks, pressed):
        sp = SPEEDS[self.speed]
        if self.cart is None:
            self.cart = self.kin.pose(self.target)
        allow = np.array(LOCKS[self.lock][1], float)
        if self.step_mode:
            v = np.array([flicks.get("ly", 0), -flicks.get("lx", 0), flicks.get("ry", 0)], float)
            v = v * sp["cart_step"] * allow
            dpitch = sp["rot_step"] * (("up" in pressed) - ("down" in pressed))
            droll = -flicks.get("rx", 0) * sp["rot_step"]
            # one axis per flick: diagonal flicks would move two axes at once
            if np.count_nonzero(v) > 1:
                k = np.argmax(np.abs([pad.ly, pad.lx, pad.ry]) * allow)
                v = np.where(np.arange(3) == k, v, 0.0)
        else:
            v = np.array([deadzone(pad.ly), -deadzone(pad.lx), deadzone(pad.ry)])
            v = v * sp["cart"] * allow * dt
            dpitch = sp["rot"] * dt * (pad.held("up") - pad.held("down"))
            droll = -deadzone(pad.rx) * sp["rot"] * dt

        new[4] += droll
        if not np.any(v) and dpitch == 0:
            self.at_limit = False
            return new
        want = self.cart + np.array([*v, dpitch])
        q, perr, aerr = self.kin.ik(want, self.target)
        if perr > IK_TOL:
            # out of reach (or a joint limit): stay where we are rather than drift off the line
            self.at_limit = True
            self.message = "Reach / joint limit"
            return new
        self.at_limit = False
        if aerr > np.deg2rad(1.0):
            # pitch can't be held here; keep the position exact and accept the achieved pitch
            want[3] = self.kin.pose(q)[3]
        self.cart = want
        new[:4] = q[:4]
        return new

    # --- misc ------------------------------------------------------------------------------
    def _home_step(self, dt):
        step = SPEEDS[0]["joint"] * dt
        d = np.clip(self.home - self.target, -step, step)
        self.target = np.clip(self.target + d, self.lo, self.hi)
        self.cart = None
        self.moving = bool(np.any(np.abs(d) > 1e-9))
        if not self.moving:
            self.homing = False
            self.message = "At home"

    def sync_to(self, q):
        """Re-anchor the target on a measured pose (after an e-stop, or when the real arm
        was moved by hand), so the next jog starts from where the arm really is."""
        self.target = np.clip(np.asarray(q, float), self.lo, self.hi)
        self.cart = None

    def tcp(self):
        """Commanded (x, y, z, pitch) or None without a kinematic model."""
        if self.kin is None:
            return None
        return self.cart.copy() if self.cart is not None else self.kin.pose(self.target)

    def status(self):
        return JogStatus(
            mode=self.mode, joint=self.joint, joint_name=SHORT[ARM[self.joint]],
            speed=SPEEDS[self.speed]["name"], lock=LOCKS[self.lock][0],
            enabled=self.deadman and not self.estop and not self.position_lock,
            deadman=self.deadman, position_lock=self.position_lock, estop=self.estop,
            homing=self.homing, moving=self.moving, at_limit=self.at_limit, message=self.message)
