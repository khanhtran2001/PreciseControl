"""ControlCore: takes Commands, holds JogState and the joint target, asks the active mode to move it."""
import numpy as np

from ..modes.base import Result
from .state import LEVELS, LOCKS, OVERRIDES

JOG_MEMORY = 0.15   # s after the last speed jog that still counts as "moving" (chosen)
GRIPPER = 5
GRIPPER_STEP = np.deg2rad(5.0)


class ControlCore:
    def __init__(self, modes, arbiter, state, q0, lo, hi):
        self.modes = modes          # {coord name: Mode}, only the ones that exist
        self.arbiter = arbiter
        self.state = state
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)
        self.q_target = np.clip(np.asarray(q0, float), self.lo, self.hi)
        self._since_jog = 1e9

    @property
    def jogging(self):
        return self._since_jog < JOG_MEMORY

    def tick(self, dt):
        """Once per control cycle, before the commands."""
        self._since_jog += dt

    def handle(self, command, dt):
        """Apply one Command. Returns modes.base.Result."""
        why = self.arbiter.refuse(command, self.state, self.jogging)
        if why:
            return Result(refused=why)
        r = getattr(self, "_" + command.kind, self._missing)(command, dt)
        if r.q is not None:
            self.q_target = r.q
            if command.args.get("how") == "speed":
                self._since_jog = 0.0
        return r

    def sync_to(self, q):
        """Restart the target from a measured pose (after an E-STOP, a reconnect, a hand move)."""
        self.q_target = np.clip(np.asarray(q, float), self.lo, self.hi)

    # --- moves ------------------------------------------------------------------------------
    def _jog(self, c, dt):
        mode = self.modes[self.state.coord]
        if c.args["axis"] not in mode.axes:
            return Result(refused=f"{mode.name} has no axis {c.args['axis']}")
        return mode.apply(c, self.state, self.q_target.copy(), dt)

    def _gripper(self, c, dt):
        v = c.args["value"]
        q = self.q_target.copy()
        speed = LEVELS[self.state.override].grip or LEVELS["1%"].grip
        q[GRIPPER] += v * (GRIPPER_STEP if c.args["how"] == "step" else speed * dt)
        q = np.clip(q, self.lo, self.hi)
        if q[GRIPPER] == self.q_target[GRIPPER]:
            return Result(refused="the gripper is at its limit")
        return Result(q)

    # --- choices ----------------------------------------------------------------------------
    def _set_coord(self, c, dt):
        return self._pick("coord", tuple(self.modes), c.args["to"])

    def _set_lock(self, c, dt):
        return self._pick("lock", LOCKS, c.args["to"])

    def _set_override(self, c, dt):
        to = c.args["to"]
        if to in ("up", "down"):
            i = OVERRIDES.index(self.state.override) + (1 if to == "up" else -1)
            to = OVERRIDES[min(max(i, 0), len(OVERRIDES) - 1)]
        return self._pick("override", OVERRIDES, to)

    def _pick(self, field, options, to):
        if to == "next":
            to = options[(options.index(getattr(self.state, field)) + 1) % len(options)]
        if to not in options:
            return Result(refused=f"{to} is not built yet" if field == "coord" else f"no {field} {to}")
        setattr(self.state, field, to)
        return Result()

    def _select_joint(self, c, dt):
        to, s = c.args["to"], self.state
        if s.coord != "JOINT":
            return Result(refused="joints are selected in JOINT mode")
        j = {"next": s.joint + 1, "prev": s.joint - 1}.get(to, to)
        if not isinstance(j, int):
            return Result(refused=f"no joint {to}")
        s.joint = min(max(j, 0), 4)
        s.stick_centre_pending = True
        return Result()

    def _stick_centred(self, c, dt):
        self.state.stick_centre_pending = False
        return Result()

    def _deadman(self, c, dt):
        self.state.deadman = bool(c.args["on"])
        return Result()

    def _position_lock(self, c, dt):
        self.state.position_lock = bool(c.args["on"])
        return Result()

    def _estop(self, c, dt):
        self.state.estop = True
        self._since_jog = 1e9
        return Result()

    def _clear_estop(self, c, dt):
        self.state.estop = False
        return Result()

    def _missing(self, c, dt):
        return Result(refused=f"{c.kind} is not built yet")
