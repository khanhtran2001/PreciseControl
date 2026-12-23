"""TRIAL: the calibration screen, on a simulated arm with a wiring fault for you to find.

    python -m precisecontrol.trial_calib          # then open http://localhost:8766

Simulation only: this program never opens the arm, and it saves nothing. Sliders stand in for your
hands. See-through blue = where the arm really is. Yellow = what the program believes from the motor
counts. They match only when the calibration is right.
What to try, and what to decide: docs/trials/calibration-screen.md
"""
import argparse
import threading
import time

import numpy as np

from .arm.calib import RAD_PER_COUNT, TwinCalibration
from .arm.direction_check import INSTRUCTIONS, judge, moved_wrong
from .config import DEFAULT_MODEL
from .profile import ArmProfile
from .sim import SimTwin
from .ui.dashboard import Dashboard

HZ = 30
# an example LeRobot calibration (counts), so the demo needs no file from the arm
EXAMPLE = {"shoulder_pan": (914, 2919), "shoulder_lift": (715, 3109), "elbow_flex": (1013, 3209),
           "wrist_flex": (812, 3141), "wrist_roll": (0, 4095), "gripper": (1779, 3251)}
FAULTS = {"none": "No fault", "reversed": "One motor reversed", "swapped": "Motors 2 and 3 swapped"}


def example_calibration():
    return TwinCalibration.from_lerobot({j: {"range_min": a, "range_max": b} for j, (a, b) in EXAMPLE.items()},
                                        source="example values")


class FakeArm:
    """An arm you move with sliders. `counts` is what its 6 motors would report."""

    def __init__(self, fault):
        self.q = np.zeros(6)
        self.fault = fault
        self.truth = example_calibration()
        if fault == "reversed":
            self.truth.sign[2] = -1

    def counts(self):
        t = self.truth
        c = np.round(t.zero + t.sign * (self.q - t.offset) / RAD_PER_COUNT)
        if self.fault == "swapped":
            c[[1, 2]] = c[[2, 1]]
        return np.clip(c, 0, 4095)


class TrialCalib:
    def __init__(self, model=DEFAULT_MODEL, fault="reversed"):
        self.profile = ArmProfile.load("so101")
        self.sim = SimTwin(model)       # what the program believes
        self.real = SimTwin(model)      # where the simulated arm really is
        self.lock = threading.Lock()
        self.restart(fault)

    def restart(self, fault):
        self.arm, self.cal = FakeArm(fault), example_calibration()
        self.step, self.before = 0, None
        self.signs = [0] * 5            # 0 = not checked yet
        self.message, self.ok = "Press Start, then move the joint with its slider.", True
        self.update()

    # --- requests from the page (web server thread) ------------------------------------------
    def on_request(self, m):
        with self.lock:
            try:
                getattr(self, "_" + {"hand": "hand", "start": "start", "check": "check",
                                     "restart": "restart_with"}[m.get("kind")])(m.get("args") or {})
            except (KeyError, ValueError, TypeError, IndexError):
                return {"ok": False, "error": "bad request"}
            self.update()
        return {"ok": True}

    def _hand(self, a):
        i = int(a["joint"])
        if not 0 <= i < 6:
            raise ValueError
        self.arm.q[i] = np.clip(np.deg2rad(float(a["deg"])), self.sim.lo[i], self.sim.hi[i])

    def _start(self, a):
        if self.step < 5:
            self.before = self.arm.counts()
            self.message, self.ok = "Now move it, about 20 to 30 degrees, then press Check.", True

    def _check(self, a):
        if self.before is None or self.step >= 5:
            return
        v = judge(self.before, self.arm.counts(), self.step)
        self.message, self.ok = v.text, v.ok
        if v.ok:
            self.signs[self.step] = v.sign
            self.cal.sign[self.step] = v.sign
            self.step, self.before = self.step + 1, None

    def _restart_with(self, a):
        if a.get("fault") not in FAULTS:
            raise ValueError
        self.restart(a["fault"])

    # --- show ----------------------------------------------------------------------------------
    def update(self):
        self.counts = self.arm.counts()
        self.q = self.cal.to_rad(self.counts)
        self.sim.show_pose(self.q)
        self.real.show_pose(self.arm.q)

    def snapshot(self):
        deg = lambda v: round(float(np.rad2deg(v)), 1)
        c, d = self.counts, self.real.data
        since = np.zeros(6) if self.before is None else c - self.before
        wrong = np.zeros(6, bool) if self.before is None else moved_wrong(self.before, c, self.step)
        done = self.step >= 5
        off = np.abs(self.q - self.arm.q)[:5].max()
        return {
            "fault": self.arm.fault, "faults": FAULTS, "step": self.step, "moving": self.before is not None,
            "instruction": "All five joints checked" if done else INSTRUCTIONS[self.step],
            "message": self.message, "ok": self.ok, "source": self.cal.source,
            "match": bool(off < np.deg2rad(1.0)),
            "steps": [{"label": n, "sign": self.signs[i]} for i, n in enumerate(self.profile.labels[:5])],
            "motors": [{"id": self.profile.servo_ids[i], "label": n, "counts": int(c[i]),
                        "min": int(self.cal.range_min[i]), "max": int(self.cal.range_max[i]),
                        "angle": deg(self.q[i]), "sign": int(self.cal.sign[i]), "since": int(since[i]),
                        "asked": i == self.step, "wrong": bool(wrong[i]),
                        "hand": deg(self.arm.q[i]), "lo": deg(self.sim.lo[i]), "hi": deg(self.sim.hi[i])}
                       for i, n in enumerate(self.profile.labels)],
            "real_poses": [[*map(float, d.geom_xpos[i]), *map(float, d.geom_xmat[i])] for i in self.geoms],
        }

    geoms = ()   # which model parts to draw; set from the Dashboard


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--port", type=int, default=8766, help="web page port")
    p.add_argument("--fault", choices=list(FAULTS), default="reversed")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    args = p.parse_args(argv)
    app = TrialCalib(args.model, args.fault)
    dash = Dashboard(app, port=args.port, every=1, page="calib.html", on_command=app.on_request)
    app.geoms = dash.geoms
    dash.start()
    end = time.monotonic() + args.seconds if args.seconds else float("inf")
    print("Simulation only, nothing is saved. Open the address above in your browser. Ctrl+C stops.")
    try:
        while time.monotonic() < end:
            with app.lock:
                dash.update(app)
            time.sleep(1 / HZ)
    except KeyboardInterrupt:
        pass
    finally:
        dash.stop()


if __name__ == "__main__":
    main()
