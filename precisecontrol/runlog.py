"""Run log: one CSV row per tick, for the failure-detection research."""
import csv
import os

import numpy as np

from .config import JOINTS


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
