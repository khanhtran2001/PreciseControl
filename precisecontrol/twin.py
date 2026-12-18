"""The digital twin: the real SO-ARM101's servo positions drive the MuJoCo model, live.

    python -m precisecontrol.twin              # live twin (read-only)
    python -m precisecontrol.twin check        # guided check: ties the real arm to the sim,
                                               #   saves ~/.config/precisecontrol/twin_calibration.json
    python -m precisecontrol.twin --torque-off # ask to release torque first (so you can move it by hand)

Read-only: nothing is written to the servos, except torque OFF when you type OFF to confirm.
Unplug the USB or switch the servo power off and on while it runs: the twin shows LOST, then
reconnects by itself.
"""
import argparse
import threading
import time

import numpy as np

from .calib import LEROBOT_CAL, RAD_PER_COUNT, TWIN_CAL, TwinCalibration
from .config import DEFAULT_MODEL, JOINTS, SHORT
from .connection import CONNECTED, ArmConnection, install_signal_handlers
from .sim import SimTwin

# How to move each joint by hand for the direction check, starting near the L pose, chosen so
# that the model angle INCREASES (worked out from the model's kinematics).
DIRECTIONS = {
    "shoulder_pan": "turn the whole arm to ITS RIGHT (clockwise, seen from above)",
    "shoulder_lift": "lean the upper arm FORWARD (toward where the gripper points)",
    "elbow_flex": "bend the elbow so the gripper goes DOWN",
    "wrist_flex": "tilt the gripper tip DOWN",
    "wrist_roll": "roll the gripper so the moving jaw goes LEFT (counter-clockwise, seen from behind the arm)",
}
MIN_MOVE = 80        # counts (~7 deg) the chosen joint must move
MAX_OTHER = 40       # counts the other joints may move meanwhile
ZERO_KEEP_DEG = 4.0  # measured L-pose zero within this of the current one: keep the current one


class TwinApp:
    def __init__(self, model=DEFAULT_MODEL, port="auto", calib=None, viewer=True, hz=60):
        self.sim = SimTwin(model)
        self.cal = calib or TwinCalibration.load()
        self.events = []
        self.conn = ArmConnection(port, on_event=self._event)
        self.viewer = viewer
        self.hz = hz
        self.lock = threading.Lock()
        self.counts = None
        self.q = None
        self.show_ref_until = 0.0  # show the model's zero (L) pose instead of the real arm
        self.running = False

    def _event(self, text):
        t = time.strftime("%H:%M:%S")
        self.events.append(f"{t} {text}")
        print(f"[{t}] {text}", flush=True)

    # --- loop ------------------------------------------------------------------------------
    def step(self):
        c = self.conn.read()
        with self.lock:
            if c is not None:
                self.counts = np.asarray(c, float)
                self.q = self.cal.to_rad(self.counts)
            if time.monotonic() < self.show_ref_until:
                self.sim.show_pose(np.zeros(6))
            elif self.q is not None:
                self.sim.show_pose(self.q)
        if self.viewer:
            self.sim.sync_viewer(self.lines())

    def lines(self):
        st = self.conn.state
        rows = [("Arm", st + ("  (read-only)" if st == CONNECTED else "")),
                ("", self.conn.reason[:70])]
        if time.monotonic() < self.show_ref_until:
            rows.append(("SHOWING", "the target L pose (model zero), not the arm"))
        lo, hi = self.sim.lo, self.sim.hi
        for i, j in enumerate(JOINTS):
            if self.counts is None:
                rows.append((SHORT[j], "-"))
                continue
            deg = np.rad2deg(self.q[i])
            flag = "  OUT OF MODEL RANGE" if not (lo[i] - 0.02 <= self.q[i] <= hi[i] + 0.02) else ""
            stale = "" if st == CONNECTED else "  (last seen)"
            rows.append((SHORT[j], f"{self.counts[i]:5.0f} cnt  {deg:+7.1f} deg{flag}{stale}"))
        rows.append(("Calibration", self.cal.source[-60:]))
        return rows

    def start(self, background=False):
        if self.viewer:
            self.sim.open_viewer()
        self.conn.connect()
        self.running = True
        if background:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
        else:
            self._run()

    def _run(self):
        dt = 1.0 / self.hz
        nxt = time.monotonic()
        while self.running:
            if self.viewer and not self.sim.viewer_running():
                self.running = False
                break
            self.step()
            nxt += dt
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()
            time.sleep(max(0.0, nxt - time.monotonic()))

    def stop(self):
        self.running = False
        if getattr(self, "thread", None) is not None:
            self.thread.join(timeout=2)
        self.conn.close()
        self.sim.close()

    # --- helpers for the guided check ------------------------------------------------------
    def wait_connected(self):
        while self.conn.state != CONNECTED:
            print(f"Waiting for the arm: {self.conn.reason}", flush=True)
            time.sleep(1.5)
            if not self.thread.is_alive():
                raise SystemExit("viewer closed")

    def snapshot(self, n=10):
        """Average of n fresh readings (counts)."""
        vals = []
        last = None
        t_end = time.monotonic() + 3
        while len(vals) < n and time.monotonic() < t_end:
            with self.lock:
                c = None if self.counts is None else self.counts.copy()
            if c is not None and (last is None or not np.array_equal(c, last) or len(vals) == 0):
                vals.append(c)
            last = c
            time.sleep(1.0 / self.hz)
        if not vals:
            raise RuntimeError("no readings from the arm")
        return np.median(np.array(vals), axis=0)


def ask(prompt, choices=None):
    while True:
        a = input(prompt).strip().lower()
        if choices is None or a in choices:
            return a
        print(f"  please answer {' / '.join(choices)}")


def offer_torque_off(app):
    tq = app.conn.torque or []
    on = [i + 1 for i, t in enumerate(tq) if t]
    if not on:
        return True
    print(f"\nTorque is ON on servos {on}: you can't move the arm by hand like this.")
    print("To release it, HOLD THE ARM with one hand (it will drop), then type OFF.")
    if ask("Type OFF to release torque, or Enter to skip: ") == "off":
        ok = app.conn.torque_off()
        print("  torque released" if ok else "  some servos did not confirm torque off")
        return ok
    return False


def run_check(app):
    cal = app.cal
    print(__doc__.split("\n")[0])
    print("\nGUIDED TWIN CHECK. Nothing is written to the servos (only torque off, if you confirm).")
    print("Watch the MuJoCo window while you move the arm: the twin moves with it.\n")
    app.wait_connected()
    offer_torque_off(app)

    sign = cal.sign.copy()
    zero = cal.zero.copy()
    offset = cal.offset.copy()
    notes = {}

    # 1. direction of each arm joint
    print("\n--- 1/3  Direction of each joint ---")
    print("Start with the arm roughly in the L pose: upper arm straight up, forearm pointing forward.")
    app.show_ref_until = time.monotonic() + 4
    print("(The twin shows that pose for 4 seconds.)")
    for i, j in enumerate(JOINTS[:5]):
        while True:
            input(f"\n[{SHORT[j]}] Hold the arm still and press Enter...")
            a = app.snapshot()
            input(f"[{SHORT[j]}] Now {DIRECTIONS[j]}, about 20-30 deg, hold it there, press Enter...")
            b = app.snapshot()
            d = b - a
            others = np.delete(np.abs(d[:5]), i)
            if abs(d[i]) < MIN_MOVE:
                moved = int(np.argmax(np.abs(d[:5])))
                hint = (f" ({SHORT[JOINTS[moved]]} moved {d[moved]:+.0f} counts instead: "
                        "wrong joint, or a servo ID mix-up?)" if abs(d[moved]) >= MIN_MOVE else "")
                print(f"  {SHORT[j]} moved only {d[i]:+.0f} counts{hint}. Let's redo it.")
                continue
            if np.max(others) > MAX_OTHER:
                k = int(np.argmax(np.abs(d[:5]) * (np.arange(5) != i)))
                print(f"  note: {SHORT[JOINTS[k]]} also moved {d[k]:+.0f} counts. Try to move only one joint.")
                if ask("  use this reading anyway? [y/n] ", ("y", "n")) != "y":
                    continue
            s = 1.0 if d[i] > 0 else -1.0
            if s != sign[i]:
                print(f"  direction is REVERSED compared to the current calibration -> sign {int(s):+d}")
            else:
                print(f"  direction matches (sign {int(s):+d}), {abs(d[i]) * np.rad2deg(RAD_PER_COUNT):.0f} deg moved")
            sign[i] = s
            with app.lock:
                cal.sign = sign.copy()
            if ask("  Move it back and forth: does the twin move the SAME way as the arm? [y/n] ",
                   ("y", "n")) != "y":
                notes[j] = "twin did not match after the sign check: needs a look"
                print("  noted. (Possible cause: the model's joint axis differs from this arm.)")
            break

    # 2. gripper
    print("\n--- 2/3  Gripper ---")
    input("Close the gripper fully (jaws touching), hold, press Enter...")
    closed = app.snapshot()[5]
    input("Open the gripper fully, hold, press Enter...")
    opened = app.snapshot()[5]
    if abs(opened - closed) < MIN_MOVE:
        print("  the gripper barely moved; keeping the previous gripper settings")
    else:
        sign[5] = 1.0 if opened > closed else -1.0
        zero[5] = closed
        span = np.rad2deg(abs(opened - closed) * RAD_PER_COUNT)
        print(f"  closed at {closed:.0f} counts, opens {span:.0f} deg (sign {int(sign[5]):+d})")
        notes["gripper_open_deg"] = round(float(span), 1)

    # 3. zero pose
    print("\n--- 3/3  Zero pose ---")
    app.show_ref_until = time.monotonic() + 5
    print("The twin now shows the model's zero pose (5 s): upper arm straight up, forearm horizontal")
    print("pointing forward, wrist straight in line with the forearm, moving jaw on top.")
    input("Put the real arm in that pose as exactly as you can, hold it, press Enter...")
    c = app.snapshot()
    with app.lock:
        cal.sign = sign.copy()
        cal.zero = zero.copy()
    measured = cal.to_rad(c)[:5]
    print("  angle of each joint in the L pose with the current zeros (should be ~0):")
    for i, j in enumerate(JOINTS[:5]):
        print(f"    {SHORT[j]:16s} {np.rad2deg(measured[i]):+6.1f} deg")
    big = [i for i in range(5) if abs(np.rad2deg(measured[i])) > ZERO_KEEP_DEG]
    if not big:
        print(f"  all within {ZERO_KEEP_DEG} deg: the LeRobot zeros match the model. Keeping them.")
        notes["zero"] = "LeRobot middle-of-range zeros confirmed by the L pose"
    else:
        names = ", ".join(SHORT[JOINTS[i]] for i in big)
        print(f"  off by more than {ZERO_KEEP_DEG} deg: {names}.")
        if ask("  Use your L pose as the zero for those joints? [y/n] ", ("y", "n")) == "y":
            for i in big:
                zero[i] = c[i]
            notes["zero"] = f"L-pose zero used for {names}"
        else:
            notes["zero"] = f"kept LeRobot zeros although {names} were off in the L pose"
    notes["l_pose_error_deg"] = {JOINTS[i]: round(float(np.rad2deg(measured[i])), 1) for i in range(5)}

    with app.lock:
        cal.sign, cal.zero, cal.offset = sign, zero, offset
        cal.source = "twin check (unsaved)"
    # range report: does the arm's calibrated range fit the model's joint limits?
    lo, hi = cal.model_range()
    print("\nRange check (arm's calibrated range in model degrees vs the model's limits):")
    for i, j in enumerate(JOINTS[:5]):
        l, h = np.rad2deg([lo[i], hi[i]])
        ml, mh = np.rad2deg([app.sim.lo[i], app.sim.hi[i]])
        warn = "  <- arm can go past the model limit" if l < ml - 3 or h > mh + 3 else ""
        print(f"    {SHORT[j]:16s} arm {l:+7.1f} .. {h:+7.1f}   model {ml:+7.1f} .. {mh:+7.1f}{warn}")

    if ask(f"\nSave this calibration to {TWIN_CAL}? [y/n] ", ("y", "n")) == "y":
        path = cal.save(TWIN_CAL, notes=notes)
        cal.source = path
        print(f"Saved {path}. The twin, and later the arm control, use it from now on.")
    print("\nNow check by eye: move each joint by hand and compare. The twin keeps running;")
    print("close the MuJoCo window or press Ctrl+C to finish.")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("action", nargs="?", default="live", choices=["live", "check"])
    p.add_argument("--port", default="auto")
    p.add_argument("--model", default=DEFAULT_MODEL)
    p.add_argument("--lerobot-calib", default=LEROBOT_CAL)
    p.add_argument("--ignore-saved", action="store_true", help="start from the LeRobot calibration")
    p.add_argument("--torque-off", action="store_true", help="offer to release torque at start")
    p.add_argument("--headless", action="store_true", help="no viewer (prints angles instead)")
    a = p.parse_args(argv)

    install_signal_handlers()
    cal = TwinCalibration.load(None if a.ignore_saved else TWIN_CAL, a.lerobot_calib)
    print(f"Calibration: {cal.source}")
    app = TwinApp(a.model, a.port, cal, viewer=not a.headless)
    try:
        if a.action == "check":
            app.start(background=True)
            run_check(app)
            while app.running:
                time.sleep(0.2)
        else:
            app.start(background=True)
            if a.torque_off:
                app.wait_connected()
                offer_torque_off(app)
            while app.running:
                if a.headless and app.q is not None:
                    print("\r" + "  ".join(f"{np.rad2deg(v):+6.1f}" for v in app.q), end="", flush=True)
                time.sleep(0.2)
    except KeyboardInterrupt:
        print()
    finally:
        app.stop()
        print("Disconnected.")


if __name__ == "__main__":
    main()
