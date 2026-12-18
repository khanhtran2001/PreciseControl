"""Run the jog controller.

    python -m precisecontrol                 # gamepad -> MuJoCo twin (no real arm)
    python -m precisecontrol --demo          # no gamepad: scripted inputs, to check the sim
    python -m precisecontrol --headless      # no viewer window (tests, ssh)
"""
import argparse
import time

import numpy as np

from .config import ARM, CONTROL_HZ, DEFAULT_MODEL, JOINTS, SHORT
from .gamepad import PadState, PygamePad, ScriptedPad
from .jog import CART_MODE, LOCKS, Jogger
from .kinematics import Kinematics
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


def status_lines(jog, q):
    st = jog.status()
    state = "E-STOP" if st.estop else ("LOCKED" if st.position_lock else
                                       ("ENABLED" if st.deadman else "idle (hold RB)"))
    rows = [("Mode", st.mode.upper()), ("State", state), ("Speed", st.speed)]
    if st.mode == CART_MODE:
        rows.append(("Axis lock", st.lock + ("  [LIMIT]" if st.at_limit else "")))
    else:
        rows.append(("Selected", st.joint_name))
    tcp = jog.tcp()
    if tcp is not None:
        rows.append(("TCP mm", f"X {tcp[0]*1000:+7.1f}  Y {tcp[1]*1000:+7.1f}  Z {tcp[2]*1000:+7.1f}"))
        rows.append(("Pitch", f"{np.rad2deg(tcp[3]):+6.1f} deg"))
    for i, j in enumerate(JOINTS):
        mark = " <" if i == st.joint and i < len(ARM) else ""
        rows.append((SHORT[j], f"{np.rad2deg(q[i]):+7.2f} deg{mark}"))
    rows.append(("", st.message))
    return rows


def markers(jog):
    """Target TCP (green) and, in Cartesian mode, dots along the axes that are free to move."""
    tcp = jog.tcp()
    if tcp is None:
        return []
    p = tcp[:3]
    out = [(p, (0.1, 0.9, 0.2, 0.9), 0.006)]
    if jog.mode == CART_MODE:
        colors = [(1, 0.2, 0.2, 0.6), (0.2, 1, 0.2, 0.6), (0.3, 0.5, 1, 0.6)]
        for k, free in enumerate(LOCKS[jog.lock][1]):
            if not free:
                continue
            for s in np.linspace(-0.06, 0.06, 13):
                if abs(s) > 1e-9:
                    out.append((p + s * np.eye(3)[k], colors[k], 0.0025))
    return out


def run(args):
    sim = SimTwin(args.model)
    jog = Jogger(sim.lo, sim.hi, q0=np.zeros(6), kin=Kinematics(model=sim.model))
    sim.reset(jog.target)
    pad = ScriptedPad(demo_pad) if args.demo else PygamePad()
    print(f"Controller: {pad.name}")
    if not args.headless:
        sim.open_viewer()

    dt = 1.0 / CONTROL_HZ
    t_end = time.monotonic() + args.seconds if args.seconds else None
    next_t = time.monotonic()
    try:
        while True:
            if t_end and time.monotonic() > t_end:
                break
            if not args.headless and not sim.viewer_running():
                break
            target = jog.update(pad.read(), dt)
            sim.set_target(target)
            sim.step(dt)
            if not args.headless:
                sim.sync_viewer(status_lines(jog, sim.q()), markers(jog))
            next_t += dt
            time.sleep(max(0.0, next_t - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        sim.close()
    return jog, sim


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL, help="MuJoCo scene.xml of the SO101")
    p.add_argument("--demo", action="store_true", help="scripted inputs instead of a gamepad")
    p.add_argument("--headless", action="store_true", help="no viewer window")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = run until closed)")
    run(p.parse_args(argv))


if __name__ == "__main__":
    main()
