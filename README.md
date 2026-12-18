# PreciseControl

Precise, pendant-style jog control for the **SO-ARM101** with a game controller, and a live
MuJoCo twin. Teleoperation is good for complex motions. This is for the small, exact ones:
moving straight up by 2 mm, along a single axis, or holding position while you close the gripper.

## Status

| Step | What | State |
|---|---|---|
| 1 | Simulation twin driven by the gamepad (joint jog, speeds, deadman, position lock, e-stop) | done |
| 2 | Jog modes: Cartesian X/Y/Z with axis lock, tool pitch, step jog | next |
| 3 | Real SO-ARM101 mirrored live with the simulation | planned |
| 4 | Control dashboard (sim view, mode, selected joint, locks, angles) | planned |

## Run

Uses the venv and MuJoCo model already in `~/Projects/SO_ARM101_Simu` (mujoco, pygame).

```bash
cd ~/Projects/Precise_Control
PY=~/Projects/SO_ARM101_Simu/.venv/bin/python
$PY -m precisecontrol.gamepad        # 1. check your controller: sticks and buttons print live
$PY -m precisecontrol                # 2. jog the simulated arm with the controller
$PY -m precisecontrol --demo         #    no controller? scripted inputs
$PY -m unittest discover -s tests -t .   # tests, no hardware needed
```

Another model path: `--model path/to/scene.xml` or `PRECISE_MODEL=...`.

## Controls

Button names are Xbox positions. On a PlayStation pad: A = Cross, B = Circle, X = Square, Y = Triangle,
RB = R1, LB = L1, RT = R2, LT = L2, Back = Share/Create, Start = Options.

| Input | Action |
|---|---|
| **RB (hold)** | deadman: nothing moves unless it is held |
| Left stick up/down | jog the selected joint |
| D-pad left/right | select joint J1 pan ... J5 wrist roll |
| RT / LT | open / close the gripper |
| LB | speed: coarse -> fine -> ultra-fine (starts on fine) |
| B | position lock on/off (arm frozen, gripper still works) |
| A (with RB) | go to the home pose |
| Back | E-STOP (hold position); Start clears it |

Speeds at full stick: coarse 34 deg/s, fine 8.6 deg/s, ultra-fine 1.7 deg/s. The stick has a
deadzone and a squared response, so small deflections are much slower than full deflection.

## Layout

- `precisecontrol/gamepad.py`: SDL GameController input (Xbox, PlayStation and Switch pads share one layout)
- `precisecontrol/jog.py`: pendant logic. Pure: PadState in, joint target out, no hardware
- `precisecontrol/sim.py`: MuJoCo twin, viewer with status overlay
- `precisecontrol/__main__.py`: control loop at 100 Hz
