"""Jog logic, like the teach pendant of an industrial arm.

Pure logic: it reads a PadState (plus optional commands from the dashboard) and returns a
6-joint target (rad). No hardware, no viewer, so the same code drives the simulation and the
real arm and is tested without either.

Controls (Xbox names; on a PS2-style pad R1=RB, L1=LB, 1=Y, 2=B, 3=A, 4=X, SELECT=Back):

  Always
    RB (hold)         deadman / enable. Nothing moves unless it is held.
    Y                 mode: JOINT <-> CARTESIAN
    LB                speed: coarse -> fine -> ultra-fine -> step
    RT / LT           open / close gripper
    B                 position lock on/off (freeze the arm; gripper still works)
    A (with RB)       go to the home pose
    Start             save the current pose as a teach point (clears E-STOP when in E-STOP)
    Back              E-STOP (hold position); Start clears it

  JOINT mode
    Left stick Y      jog the selected joint
    D-pad left/right  select joint J1..J5

  CARTESIAN mode, three frames (D-pad left/right cycles BASE -> TOOL -> CYLINDER):
               left stick up/down   left stick left/right   right stick up/down
    BASE       X forward/back       Y left/right            Z up/down
    TOOL       along the gripper    sideways                tool "up" (normal)
    CYLINDER   reach in/out         swing around the base   Z up/down
    Right stick X     wrist roll (J5)
    D-pad up/down     tool pitch
    X                 axis lock: FREE -> 3 ONLY -> 1 ONLY -> 2 ONLY -> 1+2 (3 locked)
                      (1, 2, 3 are the three axes of the frame in the table above)

  STEP speed: every flick of a stick (or D-pad press) moves exactly one increment
  (1 mm, 0.5 deg) and stops, like the incremental mode of a pendant.

Go-to moves (home, teach points, a typed X/Y/Z from the dashboard) run only while the deadman
is held, at the current speed preset (at least "fine"), in a straight line for Cartesian targets.
"""
from dataclasses import dataclass

import numpy as np

from .config import ARM, DEFAULT_SPEED, GRIPPER_SPEED, SHORT, SPEEDS
from .gamepad import Edges, deadzone

JOINT_MODE, CART_MODE = "joint", "cartesian"
FRAMES = ["BASE", "TOOL", "CYLINDER"]
AXIS_NAMES = {"BASE": ("X", "Y", "Z"), "TOOL": ("APPROACH", "SIDE", "NORMAL"),
              "CYLINDER": ("REACH", "SWING", "Z")}
LIMIT_MARGIN = np.deg2rad(2.0)  # stay this far inside the model joint limits

# axis lock presets: which of the frame's three axes may move
LOCKS = [
    ("FREE", (True, True, True)),
    ("3 ONLY", (False, False, True)),
    ("1 ONLY", (True, False, False)),
    ("2 ONLY", (False, True, False)),
    ("1+2 PLANE", (True, True, False)),
]
STEP_FLICK = 0.6   # stick deflection that counts as one flick in step mode
IK_TOL = 5e-4      # m: if the IK can't get closer than this, the point is out of reach
MAX_WEB_STEP = 0.005  # m: largest single step the dashboard may send without the deadman


@dataclass
class JogStatus:
    mode: str
    frame: str
    axis_names: tuple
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
    goto: str
    message: str


def lock_label(lock, frame):
    """'3 ONLY' in the BASE frame reads 'Z ONLY'."""
    name, allow = LOCKS[lock]
    ax = AXIS_NAMES[frame]
    if name == "FREE":
        return "FREE"
    free = [ax[k] for k in range(3) if allow[k]]
    return " + ".join(free) + (" ONLY" if len(free) == 1 else " PLANE")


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
        self.frame = "BASE"
        self.joint = 1  # start on the shoulder lift: the obvious "up/down" joint
        self.speed = DEFAULT_SPEED
        self.lock = 0
        self.position_lock = False
        self.estop = False
        self.deadman = False
        self.moving = False
        self.at_limit = False
        self.cart = None  # Cartesian reference (x, y, z, pitch); kept, not re-measured, so locks stay exact
        self.goto = None  # active go-to: {"kind": "joint"|"cart", "target": ..., "label": str, "free": bool}
        self.points = []  # teach points: {"name", "q"}
        self.message = "Hold RB to move"
        self.edges = Edges()
        self._flick = {}

    # ------------------------------------------------------------------------------------
    @property
    def step_mode(self):
        return SPEEDS[self.speed].get("step", False)

    @property
    def homing(self):
        return self.goto is not None and self.goto["label"] == "home"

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
        if self.goto is not None and self.goto.get("free"):
            # a small bounded step from the dashboard: runs without the deadman
            self._goto_step(dt)
            return self.target.copy()
        if not self.deadman:
            return self.target.copy()
        if self.goto is not None:
            self._goto_step(dt)
            return self.target.copy()

        new = self.target.copy()
        # gripper works even with position lock on: you usually lock the arm to grasp
        new[5] += (pad.rt - pad.lt) * GRIPPER_SPEED * SPEEDS[self.speed]["grip"] * dt
        if not self.position_lock:
            if self.mode == JOINT_MODE:
                new = self._jog_joint(pad, dt, new, flicks)
            else:
                new = self._jog_cart(pad, dt, new, flicks, pressed)
        new = np.clip(new, self.lo, self.hi)
        self.moving = bool(np.any(np.abs(new - self.target) > 1e-9))
        self.target = new
        return self.target.copy()

    # --- buttons (and the same actions from the dashboard) --------------------------------
    def _buttons(self, pressed):
        if "back" in pressed:
            self.estop = True
            self.goto = None
        if "start" in pressed:
            if self.estop:
                self.estop = False
                self.message = "E-STOP cleared"
            else:
                self.save_point()
        if "lb" in pressed:
            self.set_speed((self.speed + 1) % len(SPEEDS))
        if "b" in pressed:
            self.set_position_lock(not self.position_lock)
        if "y" in pressed:
            self.set_mode(CART_MODE if self.mode == JOINT_MODE else JOINT_MODE)
        if "a" in pressed and self.deadman and not self.estop:
            self.go_home()
        if self.mode == JOINT_MODE:
            if "right" in pressed:
                self.select_joint(self.joint + 1)
            if "left" in pressed:
                self.select_joint(self.joint - 1)
        else:
            if "right" in pressed:
                self.set_frame(FRAMES[(FRAMES.index(self.frame) + 1) % len(FRAMES)])
            if "left" in pressed:
                self.set_frame(FRAMES[(FRAMES.index(self.frame) - 1) % len(FRAMES)])
            if "x" in pressed:
                self.set_lock((self.lock + 1) % len(LOCKS))

    def set_mode(self, mode):
        if mode == CART_MODE and self.kin is None:
            self.message = "Cartesian mode needs the kinematic model"
            return
        self.mode = mode
        self.cart = None  # re-anchored from the current target on the next Cartesian tick
        self.message = f"Mode: {mode.upper()}" + (f" ({self.frame})" if mode == CART_MODE else "")

    def set_frame(self, frame):
        if frame not in FRAMES:
            raise ValueError(frame)
        self.frame = frame
        self.cart = None
        self.message = f"Frame: {frame}  ({' / '.join(AXIS_NAMES[frame])})"

    def set_speed(self, i):
        self.speed = int(i) % len(SPEEDS)
        self.message = f"Speed: {SPEEDS[self.speed]['name']}"

    def set_lock(self, i):
        self.lock = int(i) % len(LOCKS)
        self.message = f"Axis lock: {lock_label(self.lock, self.frame)}"

    def set_position_lock(self, on):
        self.position_lock = bool(on)
        self.message = "Position LOCKED" if on else "Position unlocked"

    def select_joint(self, j):
        self.joint = int(np.clip(j, 0, len(ARM) - 1))
        self.message = f"Selected {SHORT[ARM[self.joint]]}"

    def stop_goto(self):
        if self.goto is not None:
            self.message = f"Stopped: {self.goto['label']}"
        self.goto = None

    # --- teach points and go-to ------------------------------------------------------------
    def save_point(self, name=None):
        name = name or f"P{len(self.points) + 1}"
        self.points = [p for p in self.points if p["name"] != name]
        self.points.append({"name": name, "q": self.target.copy()})
        self.message = f"Saved {name}"
        return name

    def delete_point(self, name):
        self.points = [p for p in self.points if p["name"] != name]

    def go_home(self):
        self.goto = {"kind": "joint", "target": np.clip(self.home, self.lo, self.hi), "label": "home"}
        self.message = "Going home (keep holding RB)"

    def go_point(self, name, straight=True):
        p = next((p for p in self.points if p["name"] == name), None)
        if p is None:
            self.message = f"No teach point {name}"
            return False
        if straight and self.kin is not None:
            pose = self.kin.pose(p["q"])
            self.goto = {"kind": "cart", "target": pose, "roll": p["q"][4], "grip": p["q"][5],
                         "fallback": p["q"].copy(), "label": name}
        else:
            self.goto = {"kind": "joint", "target": p["q"].copy(), "label": name}
        self.message = f"Going to {name} (keep holding RB)"
        return True

    def go_xyz(self, x=None, y=None, z=None, pitch=None):
        """Straight-line move of the tool point to a typed position (m; None = keep)."""
        if self.kin is None:
            return False
        cur = self.kin.pose(self.target)
        tgt = cur.copy()
        for k, v in enumerate((x, y, z, pitch)):
            if v is not None:
                tgt[k] = v
        q, perr, _ = self.kin.ik(tgt, self.target, iters=100)
        if perr > 1e-3:
            self.message = "That point is out of reach"
            return False
        self.goto = {"kind": "cart", "target": tgt, "roll": self.target[4], "grip": self.target[5],
                     "label": "go to XYZ"}
        self.message = "Going to XYZ (keep holding RB)"
        return True

    def step(self, axis, delta):
        """One small step from the dashboard along axis 0..2 of the current frame (m), or
        joint `axis` in JOINT mode (rad). Bounded, so it runs without the deadman."""
        if self.estop or self.position_lock:
            return False
        if self.mode == JOINT_MODE or self.kin is None:
            delta = float(np.clip(delta, -np.deg2rad(2), np.deg2rad(2)))
            tgt = self.target.copy()
            tgt[int(axis)] += delta
            self.goto = {"kind": "joint", "target": np.clip(tgt, self.lo, self.hi),
                         "label": "step", "free": True}
            return True
        delta = float(np.clip(delta, -MAX_WEB_STEP, MAX_WEB_STEP))
        d = np.zeros(3)
        d[int(axis)] = delta
        base = self._frame_to_pose(self.kin.pose(self.target) if self.cart is None else self.cart, d)
        self.goto = {"kind": "cart", "target": base, "roll": self.target[4], "grip": self.target[5],
                     "label": "step", "free": True}
        return True

    def _goto_step(self, dt):
        g = self.goto
        sp = SPEEDS[max(1, min(self.speed, 2))] if self.step_mode else SPEEDS[self.speed]
        if g["label"] == "home":
            sp = SPEEDS[0]
        if g.get("free"):
            sp = SPEEDS[1]
        if g["kind"] == "joint":
            step = sp["joint"] * dt
            d = np.clip(g["target"] - self.target, -step, step)
            self.target = np.clip(self.target + d, self.lo, self.hi)
            done = np.max(np.abs(g["target"] - self.target)) < 1e-6
        else:
            cur = self.cart if self.cart is not None else self.kin.pose(self.target)
            err = g["target"] - cur
            n = np.linalg.norm(err[:3])
            lin = sp["cart"] * dt
            ang = sp["rot"] * dt
            stepv = err.copy()
            if n > lin:
                stepv[:3] *= lin / n
            stepv[3] = np.clip(err[3], -ang, ang)
            want = cur + stepv
            q, perr, _ = self.kin.ik(want, self.target)
            if perr > IK_TOL:
                if "fallback" in g:  # straight line blocked: go joint-space instead
                    self.goto = {"kind": "joint", "target": g["fallback"], "label": g["label"]}
                    self.message = f"Straight line to {g['label']} blocked, moving joint by joint"
                    return
                self.at_limit = True
                self.message = f"{g['label']}: reach / joint limit, stopped"
                self.goto = None
                return
            new = self.target.copy()
            new[:4] = q[:4]
            for k, key in ((4, "roll"), (5, "grip")):
                rstep = sp["rot"] * dt
                new[k] += np.clip(g[key] - new[k], -rstep, rstep)
            self.target = np.clip(new, self.lo, self.hi)
            self.cart = want
            done = (np.linalg.norm(g["target"][:3] - want[:3]) < 1e-5 and abs(g["target"][3] - want[3]) < 1e-4
                    and abs(g["roll"] - self.target[4]) < 1e-4 and abs(g["grip"] - self.target[5]) < 1e-4)
        self.moving = True
        if done:
            self.message = "At home" if g["label"] == "home" else f"Reached {g['label']}"
            self.goto = None
            self.moving = False
            if g["kind"] == "joint":
                self.cart = None

    # --- flicks ----------------------------------------------------------------------------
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
    def _jog_joint(self, pad, dt, new, flicks):
        sp = SPEEDS[self.speed]
        if self.step_mode:
            new[self.joint] += flicks.get("ly", 0) * sp["joint_step"]
        else:
            new[self.joint] += deadzone(pad.ly) * sp["joint"] * dt
        return new

    # --- Cartesian jog ---------------------------------------------------------------------
    def frame_axes(self, pose=None):
        """Unit vectors (3, 3) of the current frame's axes at `pose`, in the base frame."""
        pose = self.kin.pose(self.target) if pose is None else pose
        if self.frame == "BASE":
            return np.eye(3)
        if self.frame == "TOOL":
            _, a = self.kin.fk(self.target)
            side = np.cross([0, 0, 1.0], a)
            if np.linalg.norm(side) < 1e-6:  # pointing straight up/down: use the radial plane
                r = np.array([pose[0], pose[1], 0.0])
                side = np.cross([0, 0, 1.0], r / max(np.linalg.norm(r), 1e-9))
            side /= np.linalg.norm(side)
            normal = np.cross(a, side)
            return np.array([a, side, normal])
        r = np.array([pose[0], pose[1], 0.0])
        r = r / max(np.linalg.norm(r), 1e-9)
        return np.array([r, np.cross([0, 0, 1.0], r), [0, 0, 1.0]])

    def _frame_to_pose(self, pose, d):
        """Apply a displacement d (3, in the current frame's axes) to pose (x, y, z, pitch)."""
        out = pose.copy()
        if self.frame == "CYLINDER":
            # exact cylindrical move: swing keeps the radius (a straight step would drift out)
            r = np.hypot(pose[0], pose[1])
            th = np.arctan2(pose[1], pose[0])
            r2 = max(r + d[0], 0.02)
            th2 = th + d[1] / max(r, 0.02)
            out[0], out[1], out[2] = r2 * np.cos(th2), r2 * np.sin(th2), pose[2] + d[2]
            return out
        out[:3] = pose[:3] + self.frame_axes(pose).T @ d
        return out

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
        want = self._frame_to_pose(self.cart, v)
        want[3] += dpitch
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
            mode=self.mode, frame=self.frame, axis_names=AXIS_NAMES[self.frame],
            joint=self.joint, joint_name=SHORT[ARM[self.joint]],
            speed=SPEEDS[self.speed]["name"], lock=lock_label(self.lock, self.frame),
            enabled=self.deadman and not self.estop and not self.position_lock,
            deadman=self.deadman, position_lock=self.position_lock, estop=self.estop,
            homing=self.homing, moving=self.moving, at_limit=self.at_limit,
            goto="" if self.goto is None else self.goto["label"], message=self.message)
