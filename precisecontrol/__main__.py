"""Run the jog controller.

    python -m precisecontrol                 # gamepad -> MuJoCo twin (no real arm)
    python -m precisecontrol --demo          # no gamepad: scripted inputs, to check the sim
    python -m precisecontrol --real mirror   # real arm read-only; the twin copies it
    python -m precisecontrol --real armed    # the gamepad drives the real arm, twin mirrors it
    python -m precisecontrol --dashboard     # + web dashboard on http://localhost:8766
    python -m precisecontrol --headless      # no viewer window (tests, ssh)
"""
import argparse
import os
import time

import numpy as np

from .config import CONTROL_HZ, DEFAULT_MODEL
from .controller import Controller, RunLog
from .gamepad import PadState, PygamePad, ScriptedPad
from .jog import Jogger
from .kinematics import Kinematics
from .robot import CAL_PATH, ArmBridge, Calibration, FeetechArm, TrackingFault
from .sim import SimTwin


def demo_pad(t):
    """Scripted inputs: joint jog, then Cartesian Z-only down/up, then X-only, then gripper."""
    s = PadState()
    s.buttons["rb"] = True
    t = t % 24
    phase = int(t // 2)
    tap = (t % 2) < 0.05
    if phase == 0:
        s.ly = 1.0                    # J2 up
    elif phase == 1:
        s.ly = -1.0                   # J2 down
    elif phase == 2:
        s.buttons["y"] = tap          # -> Cartesian
    elif phase == 3:
        s.buttons["x"] = tap          # -> Z ONLY
    elif phase == 4:
        s.ry = -1.0; s.lx = 1.0       # down; the sideways input is ignored by the lock
    elif phase == 5:
        s.ry = 1.0                    # up
    elif phase == 6:
        s.buttons["x"] = tap          # -> X ONLY
    elif phase == 7:
        s.ly = 1.0; s.ry = 1.0        # forward; Z input ignored
    elif phase == 8:
        s.ly = -1.0
    elif phase == 9:
        s.rt = 1.0
    elif phase == 10:
        s.lt = 1.0
    else:
        s.buttons["y"] = tap          # back to JOINT (the lock preset carries over the loop)
    return s


def build(args):
    sim = SimTwin(args.model)
    kin = Kinematics(model=sim.model)
    jog = Jogger(sim.lo, sim.hi, q0=np.zeros(6), kin=kin)
    pad = ScriptedPad(demo_pad) if args.demo else PygamePad()
    print(f"Controller: {pad.name}")
    bridge = None
    if args.real != "off":
        armed = args.real == "armed"
        if armed and args.demo:
            raise SystemExit("--demo can't drive the real arm")
        cal = Calibration.load(args.calib, sim.lo, sim.hi, zero=args.zero)
        if armed and not args.yes:
            print("\nThe REAL ARM will hold its pose with torque on, then follow the gamepad.")
            print("Clear the workspace. RB = deadman, Back = E-STOP, Ctrl-C = stop.")
            if input("Type ARM to continue: ").strip() != "ARM":
                raise SystemExit("not armed")
        arm = FeetechArm(args.port, allow_write=armed)
        print(f"Arm on {arm.port_name}")
        bridge = ArmBridge(arm, cal, armed=armed, torque_limit=args.torque_limit / 100.0)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log = None if args.no_log else RunLog(os.path.join(args.log_dir, f"{stamp}_{args.real if args.real != 'off' else 'sim'}.csv"))
    mode = "sim" if bridge is None else args.real
    return Controller(sim, jog, pad, bridge=bridge, mode=mode, log=log)


def loop(ctl, args, on_tick=None):
    """Fixed-rate loop. on_tick(ctl) runs after each tick (the dashboard uses it)."""
    dt = 1.0 / CONTROL_HZ
    t_end = time.monotonic() + args.seconds if args.seconds else None
    next_t = time.monotonic()
    viewer = not args.headless
    while True:
        if t_end and time.monotonic() > t_end:
            break
        if viewer and not ctl.sim.viewer_running():
            break
        ctl.tick(dt)
        if viewer:
            ctl.sim.sync_viewer(ctl.status_lines(), ctl.markers())
        if on_tick:
            on_tick(ctl)
        next_t += dt
        late = time.monotonic() - next_t
        if late > 0.5:  # we were stalled (window drag, debugger): don't try to catch up
            next_t = time.monotonic()
        time.sleep(max(0.0, next_t - time.monotonic()))


def run(args, on_tick=None):
    ctl = build(args)
    dash = None
    if args.dashboard:
        from .dashboard import Dashboard
        dash = Dashboard(ctl, host=args.dashboard_host, port=args.dashboard_port).start()
        prev = on_tick

        def on_tick(c, prev=prev):
            dash.update(c)
            if prev:
                prev(c)
    try:
        ctl.start()
        if not args.headless:
            ctl.sim.open_viewer()
        loop(ctl, args, on_tick)
    except KeyboardInterrupt:
        pass
    except TrackingFault as e:
        print(f"STOPPED: {e}")
    finally:
        ctl.stop(release=args.release_on_exit)
        ctl.sim.close()
        if dash is not None:
            dash.stop()
        if ctl.log is not None:
            print(f"Log: {ctl.log.path}")
    return ctl


def add_args(p):
    p.add_argument("--model", default=DEFAULT_MODEL, help="MuJoCo scene.xml of the SO101")
    p.add_argument("--demo", action="store_true", help="scripted inputs instead of a gamepad")
    p.add_argument("--headless", action="store_true", help="no viewer window")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = run until closed)")
    p.add_argument("--real", choices=["off", "mirror", "armed"], default="off",
                   help="off: simulation only. mirror: read the real arm, twin follows it (read-only). "
                        "armed: the gamepad drives the real arm")
    p.add_argument("--port", default="auto",
                   help="servo board serial port, e.g. /dev/ttyACM0. auto = the only one present")
    p.add_argument("--torque-limit", type=float, default=50,
                   help="armed: max servo torque in %% of the servo maximum (5-100, default 50). "
                        "Limits how hard the arm can push or squeeze; resets at servo power-off")
    p.add_argument("--calib", default=CAL_PATH, help="LeRobot calibration json of the follower")
    p.add_argument("--zero", choices=["A", "B"], default="A",
                   help="servo zero: A = middle of calibrated range (default), B = 2047")
    p.add_argument("--yes", action="store_true", help="skip the typed ARM confirmation")
    p.add_argument("--release-on-exit", action="store_true",
                   help="torque off when the program ends (support the arm!). Default: keep holding")
    p.add_argument("--dashboard", action="store_true", help="serve the web dashboard")
    p.add_argument("--dashboard-port", type=int, default=8766)
    p.add_argument("--dashboard-host", default="127.0.0.1",
                   help="0.0.0.0 to open it from another computer on your network")
    p.add_argument("--log-dir", default="logs")
    p.add_argument("--no-log", action="store_true")
    return p


def main(argv=None):
    p = add_args(argparse.ArgumentParser(description=__doc__,
                                         formatter_class=argparse.RawDescriptionHelpFormatter))
    run(p.parse_args(argv))


if __name__ == "__main__":
    main()
