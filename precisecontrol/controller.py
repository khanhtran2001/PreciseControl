"""The control loop: gamepad -> jog -> (real arm) -> MuJoCo twin, plus a run log.

Three ways to run:
  sim     the twin is the robot: it follows the jog target with physics
  mirror  read-only: the twin shows the real arm's measured pose. Move the arm by hand to check
          that the twin moves the same way before you ever arm it. The gamepad does nothing.
  armed   the gamepad drives the real arm through ArmBridge (speed cap, range clip, watchdog);
          the twin shows the measured pose, the green dot shows where you asked it to go.
"""
import csv
import os
import time

import numpy as np

from .config import JOINTS, SHORT
from .jog import CART_MODE, LOCKS
from .robot import TrackingFault


class RunLog:
    """CSV of every tick: what the operator asked for, what was sent, what the arm did.
    Columns are stable so the failure-detection code can read them."""

    def __init__(self, path):
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        self.path = path
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t", "source", "mode", "speed", "lock", "deadman", "position_lock", "estop",
                         "at_limit", "event"]
                        + [f"target_{j}" for j in JOINTS] + [f"goal_{j}" for j in JOINTS]
                        + [f"meas_{j}" for j in JOINTS] + ["tcp_x", "tcp_y", "tcp_z", "tcp_pitch"])
        self.n = 0

    def row(self, t, st, target, goal, meas, tcp, event="", source="gamepad"):
        nan6 = [np.nan] * 6
        f = lambda v: nan6 if v is None else [f"{x:.6f}" for x in v]
        self.w.writerow([f"{t:.4f}", source, st.mode, st.speed, st.lock, int(st.deadman),
                         int(st.position_lock), int(st.estop), int(st.at_limit), event]
                        + f(target) + f(goal) + f(meas) + (f(tcp) if tcp is not None else [np.nan] * 4))
        self.n += 1
        if self.n % 100 == 0:
            self.f.flush()

    def close(self):
        self.f.close()


class Controller:
    def __init__(self, sim, jog, pad, bridge=None, mode="sim", log=None, clock=time.monotonic):
        assert mode in ("sim", "mirror", "armed")
        self.sim, self.jog, self.pad, self.bridge = sim, jog, pad, bridge
        self.mode, self.log, self.clock = mode, log, clock
        self.t0 = clock()
        self.events = []        # (t, text), newest last; shown on the dashboard
        self.measured = None
        self.goal = None
        self._was_estop = False
        self.pad_name = getattr(pad, "name", "?")
        self.pad_connected = True
        # Extension hook (not used yet): another controller (teleop, a policy) can drive the
        # target, and a failure detector can hand control back to the gamepad. See handoff().
        self.source = "gamepad"
        self.external_target = None

    def event(self, text):
        t = self.clock() - self.t0
        self.events.append((t, text))
        self.events = self.events[-50:]
        print(f"[{t:7.2f}] {text}")
        return text

    # --- extension hook: failure detector -> gamepad handoff ---------------------------------
    def set_external(self, q):
        """Let an external source (teleop, a learned policy) drive the arm. q: (6,) rad target.
        The gamepad keeps its E-STOP. Pressing RB takes over at once."""
        self.source = "external"
        self.external_target = np.asarray(q, float)

    def handoff(self, reason):
        """Called by a runtime failure detector: stop the external source, hold where the arm is,
        and give control to the gamepad in Cartesian, fine speed, ready for a precise recovery."""
        self.source = "gamepad"
        self.external_target = None
        if self.measured is not None:
            self.jog.sync_to(self.measured)
        if self.bridge is not None:
            self.bridge.hold()
        self.jog.message = f"HANDOFF: {reason}. You have control"
        return self.event(f"HANDOFF to gamepad: {reason}")

    def start(self):
        if self.bridge is None:
            self.sim.reset(self.jog.target)
            self.event("Simulation only")
            return
        q = self.bridge.start()
        self.measured = q
        self.jog.sync_to(q)
        self.sim.show_pose(q)
        self.event("Real arm ARMED: torque on, holding pose" if self.mode == "armed"
                   else "Mirror: read-only, move the arm by hand")

    def tick(self, dt):
        jog = self.jog
        pad = self.pad.read()
        self.pad_connected = pad.connected
        ev = ""

        if self.mode == "sim":
            target = jog.update(pad, dt)
            if self.source == "external":
                if jog.status().deadman:
                    self.source, self.external_target = "gamepad", None
                    ev = self.event("Gamepad took over")
                elif self.external_target is not None and not jog.estop:
                    jog.sync_to(self.external_target)
                    target = jog.target.copy()
            self.sim.set_target(target)
            self.sim.step(dt)
            self.measured = self.sim.q()
            self.goal = target
        else:
            q = self.bridge.read()
            if q is not None:
                self.measured = q
                self.sim.show_pose(q)
            if self.mode == "mirror":
                target = None
            else:
                target = jog.update(pad, dt)
                st = jog.status()
                if self.source == "external":
                    if st.deadman:
                        self.source, self.external_target = "gamepad", None
                        jog.sync_to(self.measured)
                        target = jog.target.copy()
                        ev = self.event("Gamepad took over")
                    elif self.external_target is not None and not st.estop:
                        jog.sync_to(self.external_target)
                        target = jog.target.copy()
                if self._was_estop and not st.estop:
                    jog.sync_to(self.measured)  # restart from where the arm really is
                    target = jog.target.copy()
                    ev = self.event("E-STOP cleared, re-synced to the arm")
                if st.estop and not self._was_estop:
                    self.bridge.hold()
                    ev = self.event("E-STOP")
                self._was_estop = st.estop
                if not st.deadman and self.source == "gamepad" and self.bridge.goal is not None:
                    # releasing the deadman stops the arm now, not when the goal catches up
                    jog.sync_to(self.bridge.goal)
                    target = jog.target.copy()
                if not st.estop:
                    if self.bridge.command(target, dt) is None:
                        _, kind, detail = self.bridge.faults[-1]
                        jog.estop = True
                        self._was_estop = True
                        jog.message = f"FAULT: {detail}. Start to clear"
                        ev = self.event(f"FAULT {kind}: {detail}")
                self.goal = self.bridge.goal

        if self.log is not None:
            self.log.row(self.clock() - self.t0, jog.status(), target, self.goal, self.measured,
                         jog.tcp(), ev, source=self.source)

    def stop(self, release=False):
        if self.bridge is not None:
            self.bridge.close(release=release)
            self.event("Torque released" if release and self.mode == "armed" else "Arm closed")
        if self.log is not None:
            self.log.close()

    # --- what the viewer and the dashboard show --------------------------------------------
    def snapshot(self):
        jog = self.jog
        st = jog.status()
        tcp = jog.tcp()
        meas_tcp = None
        if jog.kin is not None and self.measured is not None:
            meas_tcp = jog.kin.pose(self.measured)
        return {
            "t": self.clock() - self.t0,
            "source": self.mode,
            "control": self.source,
            "pad": {"name": self.pad_name, "connected": self.pad_connected},
            "jog": st.__dict__,
            "locks": [name for name, _ in LOCKS],
            "free_axes": list(LOCKS[jog.lock][1]),
            "joints": [{"name": j, "label": SHORT[j], "selected": st.mode != CART_MODE and i == st.joint,
                        "target": _deg(jog.target[i]), "measured": _deg(None if self.measured is None
                                                                       else self.measured[i]),
                        "lo": _deg(jog.lo[i]), "hi": _deg(jog.hi[i])}
                       for i, j in enumerate(JOINTS)],
            "tcp_target": None if tcp is None else _tcp(tcp),
            "tcp_measured": None if meas_tcp is None else _tcp(meas_tcp),
            "events": [{"t": round(t, 2), "text": x} for t, x in self.events[-12:]],
            "faults": [] if self.bridge is None else [
                {"t": round(t - self.t0, 2), "kind": k, "detail": d} for t, k, d in self.bridge.faults[-10:]],
        }

    def status_lines(self):
        s = self.snapshot()
        st = s["jog"]
        state = "E-STOP" if st["estop"] else ("LOCKED" if st["position_lock"] else
                                              ("ENABLED" if st["deadman"] else "idle (hold RB)"))
        src = {"sim": "SIMULATION", "mirror": "REAL (mirror, read-only)", "armed": "REAL ARM"}[self.mode]
        rows = [("Robot", src), ("Mode", st["mode"].upper()), ("State", state), ("Speed", st["speed"])]
        if st["mode"] == CART_MODE:
            rows.append(("Axis lock", st["lock"] + ("  [LIMIT]" if st["at_limit"] else "")))
        else:
            rows.append(("Selected", st["joint_name"]))
        if s["tcp_target"]:
            p = s["tcp_target"]
            rows.append(("TCP mm", f"X {p['x']:+7.1f}  Y {p['y']:+7.1f}  Z {p['z']:+7.1f}"))
            rows.append(("Pitch", f"{p['pitch']:+6.1f} deg"))
        for jt in s["joints"]:
            v = jt["measured"] if jt["measured"] is not None else jt["target"]
            rows.append((jt["label"], f"{v:+7.2f} deg" + (" <" if jt["selected"] else "")))
        rows.append(("", st["message"]))
        return rows

    def markers(self):
        """Green: where you asked the tool to go. Orange: where the real arm's tool is.
        In Cartesian mode, dotted lines along the free axes (red X, green Y, blue Z)."""
        jog = self.jog
        tcp = jog.tcp()
        if tcp is None:
            return []
        p = tcp[:3]
        out = [(p, (0.1, 0.9, 0.2, 0.9), 0.006)]
        if self.mode == "armed" and self.measured is not None:
            out.append((jog.kin.pose(self.measured)[:3], (1.0, 0.55, 0.0, 0.9), 0.005))
        if jog.mode == CART_MODE:
            colors = [(1, 0.2, 0.2, 0.6), (0.2, 1, 0.2, 0.6), (0.3, 0.5, 1, 0.6)]
            for k, free in enumerate(LOCKS[jog.lock][1]):
                if free:
                    for s in np.linspace(-0.06, 0.06, 13):
                        if abs(s) > 1e-9:
                            out.append((p + s * np.eye(3)[k], colors[k], 0.0025))
        return out


def _deg(v):
    return None if v is None else round(float(np.rad2deg(v)), 3)


def _tcp(p):
    return {"x": round(p[0] * 1000, 2), "y": round(p[1] * 1000, 2), "z": round(p[2] * 1000, 2),
            "pitch": round(float(np.rad2deg(p[3])), 2)}
