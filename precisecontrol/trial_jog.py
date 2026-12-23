"""TRIAL: jog the simulated arm from the web page and the gamepad, through the new command layer.

    python -m precisecontrol.trial_jog            # then open http://localhost:8766
    python -m precisecontrol.trial_jog --seconds 5

Simulation only: this program never opens the arm. A gamepad is optional.
What to try, and what to decide: docs/trials/jog-screen.md
"""
import argparse
import time

import numpy as np

from .commands import Command
from .config import CONTROL_HZ, DEFAULT_MODEL
from .core.arbiter import Arbiter
from .core.control import ControlCore
from .core.state import COORDS, LEVELS, LOCKS, OVERRIDES
from .inputs.gamepad import PadState, PygamePad
from .inputs.pad import PadInput
from .inputs.screen import ScreenInput
from .kinematics import Kinematics
from .modes.cartesian import FREE, CartesianMode
from .modes.joint import JointMode
from .profile import ArmProfile
from .sim import SimTwin
from .state import RobotState
from .ui.dashboard import Dashboard

LIMIT_MARGIN = np.deg2rad(2.0)            # stay this far inside the joint limits (today's value)
QUIET = ("jog", "gripper", "deadman", "stick_centred")   # too frequent for the event list


class TrialJog:
    def __init__(self, model=DEFAULT_MODEL, pad=None, sim=None):
        self.profile = ArmProfile.load("so101")
        self.sim = sim or SimTwin(model)
        self.kin = Kinematics(model=self.sim.model)
        lo, hi = self.sim.lo + LIMIT_MARGIN, self.sim.hi - LIMIT_MARGIN
        self.kin.lo, self.kin.hi = lo, hi
        self.state = RobotState(profile=self.profile.name, connection="simulation")
        modes = {"JOINT": JointMode(lo, hi),
                 "WORLD": CartesianMode("WORLD", self.kin, frame=lambda q: np.eye(3))}
        self.core = ControlCore(modes, Arbiter(), self.state.jog, self.profile.home, lo, hi)
        self.pad, self.pad_input, self.screen = pad, PadInput(), ScreenInput()
        self._was_estop = False
        self.sim.reset(self.core.q_target)
        self._publish(PadState(connected=False))

    def on_request(self, message):
        """A request from the page (web server thread)."""
        return self.screen.push(message)

    def tick(self, dt):
        pad = self.pad.read() if self.pad else PadState(connected=False)
        self.state.t += dt
        self.core.tick(dt)
        for c in self.screen.poll() + self.pad_input.poll(pad, self.state.jog):
            self._do(c, dt)
        if self.core.state.estop and not self._was_estop:
            self.core.sync_to(self.sim.q())       # stop here, once: following every tick would let it sag
        self._was_estop = self.core.state.estop
        self.sim.set_target(self.core.q_target)
        self.sim.step(dt)
        self._publish(pad)

    def _do(self, c: Command, dt):
        r = self.core.handle(c, dt)
        s = self.state
        if c.kind in ("deadman", "stick_centred"):
            return
        text = " ".join([c.kind, *(str(round(v, 2) if isinstance(v, float) else v) for v in c.args.values())])
        s.last_command, s.refused = f"{c.source}: {text}", r.refused
        if c.kind not in QUIET or (r.refused and (not s.events or r.refused not in s.events[-1][1])):
            s.events = (s.events + [(s.t, s.last_command + (f"  REFUSED: {r.refused}" if r.refused else ""))])[-30:]

    def _publish(self, pad):
        s, j = self.state, self.state.jog
        s.q_measured, s.q_target, s.q_goal = self.sim.q(), self.core.q_target, self.core.q_target
        s.tcp_measured, s.tcp_target = self.kin.pose(s.q_measured), self.kin.pose(s.q_target)
        s.inputs = {"Pad": pad.connected, "Screen": True}
        s.owner = "Pad" if j.deadman else "Screen"
        s.why_idle = ("E-STOP is on" if j.estop else "position lock is on" if j.position_lock
                      else "" if self.core.jogging
                      else "ready" if j.deadman or not pad.connected
                      else "ready for the screen; hold R1 to use the pad")

    # --- what the page shows: RobotState in degrees and mm ------------------------------------
    def snapshot(self):
        s, j = self.state, self.state.jog
        mode, level = self.core.modes[j.coord], LEVELS[j.override]
        deg = lambda v: round(float(np.rad2deg(v)), 2)
        tcp = lambda p: {"x": p[0] * 1e3, "y": p[1] * 1e3, "z": p[2] * 1e3, "pitch": deg(p[3])}
        free = FREE[j.lock]
        return {
            "t": s.t, "backend": s.backend, "profile": s.profile, "inputs": s.inputs, "owner": s.owner,
            "jog": vars(j), "why_idle": s.why_idle, "last_command": s.last_command, "refused": s.refused,
            "coords": [{"name": c, "built": c in self.core.modes} for c in COORDS],
            "overrides": list(OVERRIDES), "locks": list(LOCKS),
            "step": {"mm": round(level.cart_step * 1e3, 2), "deg": deg(level.joint_step)},
            "axes": [{"name": a, "unit": "mm" if a in ("X", "Y", "Z") else "deg",
                      "locked": a in ("X", "Y", "Z") and a not in free,
                      "selected": j.coord == "JOINT" and i == j.joint} for i, a in enumerate(mode.axes)],
            "free_axes": [j.coord != "JOINT" and a in free for a in "XYZ"],
            "joints": [{"label": n, "measured": deg(s.q_measured[i]), "target": deg(s.q_target[i]),
                        "lo": deg(self.core.lo[i]), "hi": deg(self.core.hi[i]),
                        "selected": j.coord == "JOINT" and i == j.joint}
                       for i, n in enumerate(self.profile.labels)],
            "tcp_target": tcp(s.tcp_target), "tcp_measured": tcp(s.tcp_measured),
            "events": [{"t": t, "text": x} for t, x in s.events[-12:]],
        }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--port", type=int, default=8766, help="web page port")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    args = p.parse_args(argv)
    app = TrialJog(args.model, PygamePad())
    dash = Dashboard(app, port=args.port, page="jog.html", on_command=app.on_request).start()
    dt, nxt = 1 / CONTROL_HZ, time.monotonic()
    end = nxt + args.seconds if args.seconds else float("inf")
    print("Simulation only. Open the address above in your browser. Ctrl+C stops.")
    try:
        while time.monotonic() < end:
            app.tick(dt)
            dash.update(app)
            nxt = max(nxt + dt, time.monotonic() - 0.5)
            time.sleep(max(0.0, nxt - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        dash.stop()


if __name__ == "__main__":
    main()
