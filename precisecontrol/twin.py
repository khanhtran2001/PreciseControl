"""The digital twin: the real SO-ARM101's servo positions drive the MuJoCo model, live.

    python -m precisecontrol.twin                # live twin in the MuJoCo viewer (read-only)
    python -m precisecontrol.twin --headless     # print the angles instead
    python -m precisecontrol.twin --torque-off   # first offer to switch torque off (asks you)

Read-only: nothing is written to the servos, except torque OFF after you type OFF.
Pull the USB cable or switch the servo power off while it runs: the twin shows LOST, keeps the
last pose, and comes back by itself.
"""
import argparse
import sys
import threading
import time

import numpy as np

from .arm.calib import TwinCalibration
from .config import DEFAULT_MODEL, JOINTS, SHORT
from .arm.connection import CONNECTED, ArmConnection, install_signal_handlers

LOOP_HZ = 60
DRAW_HZ = 30
RANGE_TOL = np.deg2rad(1.0)   # how far past a model limit before "OUT OF MODEL RANGE"


class TwinApp:
    """counts -> calibration -> model pose. step() does one cycle; run() loops it at 60 Hz."""

    def __init__(self, conn, cal, sim, viewer=False, clock=time.monotonic):
        self.conn, self.cal, self.sim = conn, cal, sim
        self.viewer = viewer
        self.clock = clock
        self.lock = threading.Lock()
        self.counts = None        # last good counts (6,)
        self.q = None             # last good model angles (6,), rad, NOT clipped to the model
        self.override = None      # (q, until): show this pose instead of the arm (twin check)
        self.running = False
        self._last_draw = -1.0

    # --- one cycle -------------------------------------------------------------------------
    def step(self):
        c = self.conn.read()
        with self.lock:
            if c is not None:
                self.counts = np.asarray(c, float)
                self.q = self.cal.to_rad(self.counts)
            pose = self.q
            if self.override is not None:
                if self.clock() < self.override[1]:
                    pose = self.override[0]
                else:
                    self.override = None
            if pose is not None:
                self.sim.show_pose(pose)
        return self.q

    @property
    def live(self):
        return self.conn.state == CONNECTED and self.counts is not None

    def out_of_range(self):
        """Per joint: True if the measured angle is past the model's joint limits."""
        if self.q is None:
            return [False] * 6
        return list((self.q < self.sim.lo - RANGE_TOL) | (self.q > self.sim.hi + RANGE_TOL))

    def show_model_pose(self, q, seconds):
        """Show q (e.g. the model zero / L pose) in the viewer for a while instead of the arm."""
        with self.lock:
            self.override = (np.asarray(q, float), self.clock() + seconds)

    # --- text (overlay and --headless) -----------------------------------------------------
    def status_lines(self):
        st = self.conn.state
        rows = [("Arm", f"{st}  (read-only)" if st == CONNECTED else st),
                ("", self.conn.reason[:80])]
        if self.override is not None:
            rows.append(("SHOWING", "the model pose for reference, not the arm"))
        oor = self.out_of_range()
        stale = "" if st == CONNECTED else "  (last seen)"
        for i, j in enumerate(JOINTS):
            if self.counts is None:
                rows.append((SHORT[j], "-"))
                continue
            flag = "  OUT OF MODEL RANGE" if oor[i] else ""
            rows.append((SHORT[j], f"{self.counts[i]:5.0f} cnt  {np.rad2deg(self.q[i]):+7.1f} deg"
                                   f"{flag}{stale}"))
        rows.append(("Calibration", self.cal.source[-70:]))
        return rows

    def headless_line(self):
        if self.counts is None:
            return f"[{self.conn.state}] {self.conn.reason}"
        tag = "" if self.live else " (last seen)"
        oor = self.out_of_range()
        angles = "  ".join(f"{SHORT[j].split()[0]} {np.rad2deg(self.q[i]):+6.1f}{'!' if oor[i] else ''}"
                           for i, j in enumerate(JOINTS))
        return f"[{self.conn.state}]{tag} {angles}"

    def draw(self, force=False):
        """Redraw the viewer, at most DRAW_HZ."""
        if not self.viewer:
            return
        now = self.clock()
        if not force and now - self._last_draw < 1.0 / DRAW_HZ:
            return
        self._last_draw = now
        with self.lock:
            self.sim.sync_viewer(self.status_lines())

    # --- threads ---------------------------------------------------------------------------
    def _loop(self):
        dt = 1.0 / LOOP_HZ
        nxt = time.monotonic()
        while self.running:
            self.step()
            nxt += dt
            if time.monotonic() - nxt > 0.5:   # fell behind (e.g. a slow reconnect): resync
                nxt = time.monotonic()
            time.sleep(max(0.0, nxt - time.monotonic()))

    def start_thread(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, name="twin-loop", daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        t = getattr(self, "thread", None)
        if t is not None:
            t.join(timeout=2)
        self.conn.close()
        self.sim.close()


# --- torque off, asked ----------------------------------------------------------------------
def torque_off_flow(conn, ask=input, out=print):
    """If torque is on: explain the arm will drop, ask the human to hold it and type OFF.
    Returns True if torque is off afterwards. Call only when no other thread uses the bus."""
    if conn.state != CONNECTED:
        out(f"Torque off skipped: the arm is not connected ({conn.reason}).")
        return False
    if not conn.torque_on:
        out("Torque is already OFF: you can move the arm by hand.")
        return True
    on = [i + 1 for i, t in enumerate(conn.torque) if t]
    out(f"Torque is ON (servos {on}). Switching it off makes the arm go limp: it will DROP.")
    out("Hold the arm with one hand (upper arm and forearm), then type OFF and press Enter.")
    try:
        answer = ask("Type OFF to switch torque off, anything else keeps it on: ")
    except EOFError:
        answer = ""
    if answer.strip() != "OFF":
        out("Torque left ON. The twin still works, but the arm can't be moved by hand.")
        return False
    ok = conn.torque_off()
    out("Torque is OFF: you can move the arm by hand." if ok
        else f"Torque off was NOT confirmed by every servo: {conn.torque}. Careful.")
    return ok


def build(args, on_event=None):
    from .sim import SimTwin
    cal = TwinCalibration.load(ignore_saved=args.ignore_saved)
    sim = SimTwin(args.model)
    conn = ArmConnection(args.port, on_event=on_event)
    return TwinApp(conn, cal, sim, viewer=not args.headless)


def _print_event(state, reason):
    print(f"[{time.strftime('%H:%M:%S')}] {state}: {reason}", flush=True)


def parser():
    p = argparse.ArgumentParser(prog="python -m precisecontrol.twin", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", nargs="?", default="live", choices=["live"],
                   help="live: the live twin (default)")
    p.add_argument("--port", default="auto", help="serial port of the arm, or auto (default)")
    p.add_argument("--model", default=DEFAULT_MODEL, help="MuJoCo scene.xml of the SO101")
    p.add_argument("--headless", action="store_true", help="no viewer: print the angles")
    p.add_argument("--ignore-saved", action="store_true",
                   help="use the LeRobot defaults, not ~/.config/precisecontrol/twin_calibration.json")
    p.add_argument("--torque-off", action="store_true",
                   help="if torque is on, offer to switch it off (asks you to hold the arm)")
    return p


def prepare(args):
    """Build the app, connect, offer torque off. Main thread, before the loop thread starts."""
    app = build(args, on_event=_print_event)
    print(f"Calibration: {app.cal.source}")
    app.conn.connect()
    if args.torque_off:
        torque_off_flow(app.conn)
    elif app.conn.state == CONNECTED and app.conn.torque_on:
        print("Note: torque is ON, so the arm can't be moved by hand. "
              "Run with --torque-off to release it (you'll be asked first).")
    return app


def run_live(app):
    if app.viewer:
        app.sim.open_viewer()
    app.start_thread()
    last_print = 0.0
    while app.running:
        if app.viewer:
            if not app.sim.viewer_running():
                break
            app.draw()
            time.sleep(1.0 / DRAW_HZ)
        else:
            if time.monotonic() - last_print >= 0.5:
                last_print = time.monotonic()
                print(app.headless_line(), flush=True)
            time.sleep(0.05)


def main(argv=None):
    args = parser().parse_args(argv)
    install_signal_handlers()
    app = None
    try:
        app = prepare(args)
        run_live(app)
    except KeyboardInterrupt:
        pass
    finally:
        if app is not None:
            app.stop()
        print("Disconnected.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
