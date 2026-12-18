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
from .jog import Jogger
from .sim import SimTwin


def demo_pad(t):
    """Scripted inputs: hold RB, jog J2 up then down, switch joint, open gripper."""
    s = PadState()
    s.buttons["rb"] = True
    phase = int(t // 2) % 6
    if phase == 0:
        s.ly = 1.0
    elif phase == 1:
        s.ly = -1.0
    elif phase == 2:
        s.buttons["right"] = (t % 2) < 0.1
    elif phase == 3:
        s.ly = 1.0
    elif phase == 4:
        s.rt = 1.0
    else:
        s.lt = 1.0
    return s


def status_lines(jog, q):
    st = jog.status()
    state = "E-STOP" if st.estop else ("LOCKED" if st.position_lock else
                                       ("ENABLED" if st.deadman else "idle (hold RB)"))
    rows = [("Mode", st.mode.upper()), ("State", state), ("Speed", st.speed),
            ("Selected", st.joint_name)]
    for i, j in enumerate(JOINTS):
        mark = " <" if i == st.joint and i < len(ARM) else ""
        rows.append((SHORT[j], f"{np.rad2deg(q[i]):+7.2f} deg{mark}"))
    rows.append(("", st.message))
    return rows


def run(args):
    sim = SimTwin(args.model)
    jog = Jogger(sim.lo, sim.hi, q0=np.zeros(6))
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
                sim.sync_viewer(status_lines(jog, sim.q()))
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
