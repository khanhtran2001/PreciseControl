"""TRIAL: what you see on the screen while driving the arm. Same control as trial_jog, new screen.

    python -m precisecontrol.trial_live            # then open http://localhost:8766

Simulation only: this program never opens the arm. A gamepad is optional.
What to try, and what to decide: docs/trials/live-screen.md
"""
import argparse
import time

import numpy as np

from .config import CONTROL_HZ, DEFAULT_MODEL, JOINTS
from .inputs.gamepad import PygamePad
from .sim import SimTwin
from .trial_jog import TrialJog
from .ui.dashboard import Dashboard

# "Not following": the arm stays this far from its target for this long. Chosen for the trial, so
# normal lag and sag stay below it in simulation. The real arm needs measured values.
GAP_DEG, GAP_MM, GAP_SECONDS = 2.0, 5.0, 0.5


class BlockableSim(SimTwin):
    """The simulated arm, plus a switch that makes it stop following, as if it hit something."""
    blocked = False

    def set_target(self, q):
        if not self.blocked:
            super().set_target(q)


class TrialLive(TrialJog):
    def __init__(self, model=DEFAULT_MODEL, pad=None):
        self.geoms = []                    # visual geom ids, in the page's order (set by main)
        self._gap_time = 0.0
        super().__init__(model, pad, sim=BlockableSim(model))
        self.joint_ids = [self.sim.model.joint(j).id for j in JOINTS]
        self.zero = self.state.tcp_measured[:3].copy()

    def on_request(self, message):
        kind = message.get("kind")
        if kind == "sim_block":            # about the simulation, not a robot command
            self.sim.blocked = not self.sim.blocked
            return {"ok": True}
        if kind == "zero":                 # only a mark on the screen, the arm does not move
            self.zero = self.state.tcp_measured[:3].copy()
            return {"ok": True}
        return super().on_request(message)

    def gap(self):
        """How far the arm is from its target: (tool point in mm, worst arm joint, its error in deg)."""
        s = self.state
        err = np.rad2deg(s.q_target - s.q_measured)[:5]
        worst = int(np.argmax(np.abs(err)))
        return float(np.linalg.norm((s.tcp_target - s.tcp_measured)[:3]) * 1e3), worst, float(err[worst])

    def tick(self, dt):
        super().tick(dt)
        mm, _, deg = self.gap()
        self._gap_time = self._gap_time + dt if mm > GAP_MM or abs(deg) > GAP_DEG else 0.0

    def status(self):
        """One word and one sentence: the state of the arm, most urgent first."""
        s, j = self.state, self.state.jog
        mm, worst, deg = self.gap()
        if j.estop:
            return "E-STOP", "Stopped. Clear E-STOP to move again."
        if self._gap_time > GAP_SECONDS:
            return "NOT FOLLOWING", f"The arm is {mm:.1f} mm from its target ({self.profile.labels[worst]} is off by {abs(deg):.1f}°)."
        if s.refused:
            return "REFUSED", s.refused[0].upper() + s.refused[1:] + "."
        if j.position_lock:
            return "HOLD", "Position is locked. The gripper still works."
        if self.core.jogging:
            return "MOVING", ""
        if s.inputs.get("Pad") and not j.deadman:
            return "IDLE", "Hold R1 to move with the pad."
        return "READY", ""

    def snapshot(self):
        out = super().snapshot()
        s, j, d = self.state, self.state.jog, self.sim.data
        mm, worst, deg = self.gap()
        name, text = self.status()
        moved = (s.tcp_measured[:3] - self.zero) * 1e3
        out["live"] = {
            "status": name, "text": text, "blocked": self.sim.blocked,
            "gap": {"mm": mm, "joint": self.profile.labels[worst], "deg": deg},
            "zero": self.zero, "moved": dict(zip("xyz", moved)),
            "ghost": self._target_poses(), "joint": None}
        if j.coord == "JOINT":
            i = self.joint_ids[j.joint]
            out["live"]["joint"] = {"body": self.sim.model.body(self.sim.model.jnt_bodyid[i]).name,
                                    "pos": d.xanchor[i], "axis": d.xaxis[i]}
        return out

    def _target_poses(self):
        """Every visual part where the target would put it, for the green ghost arm."""
        self.kin.fk(self.state.q_target)
        d = self.kin.data
        return [[*d.geom_xpos[g], *d.geom_xmat[g]] for g in self.geoms]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--port", type=int, default=8766, help="web page port")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    args = p.parse_args(argv)
    app = TrialLive(args.model, PygamePad())
    dash = Dashboard(app, port=args.port, page="live.html", on_command=app.on_request)
    app.geoms = dash.geoms
    dash.start()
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
