# PreciseControl

Precise, pendant-style jog control for the **SO-ARM101** with a game controller, and a live
MuJoCo twin. Teleoperation is good for complex motions. This is for the small, exact ones:
moving straight up by 2 mm, along a single axis, or holding position while you close the gripper.

## Status

| Step | What | State |
|---|---|---|
| 1 | Simulation twin driven by the gamepad (joint jog, speeds, deadman, position lock, e-stop) | done |
| 2 | Jog modes: Cartesian X/Y/Z with axis lock, tool pitch, step jog | done |
| 3 | Real SO-ARM101 mirrored live with the simulation | next |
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

**Always**

| Input | Action |
|---|---|
| **RB (hold)** | deadman: nothing moves unless it is held |
| Y | mode: JOINT <-> CARTESIAN |
| LB | speed: coarse -> fine -> ultra-fine -> step (starts on fine) |
| RT / LT | open / close the gripper |
| B | position lock on/off (arm frozen, gripper still works) |
| A (with RB) | go to the home pose |
| Back | E-STOP (hold position); Start clears it |

**JOINT mode**

| Input | Action |
|---|---|
| Left stick up/down | jog the selected joint |
| D-pad left/right | select joint J1 pan ... J5 wrist roll |

**CARTESIAN mode** (base frame: X forward, Y left, Z up; the tool point is between the jaw tips)

| Input | Action |
|---|---|
| Left stick | X (push forward / pull back) and Y (left / right) |
| Right stick up/down | Z: straight up / down |
| Right stick left/right | wrist roll |
| D-pad up/down | tool pitch |
| X | axis lock: FREE -> Z ONLY -> X ONLY -> Y ONLY -> XY PLANE (height locked) |

While you jog in Cartesian mode the tool pitch is held, so going down keeps the gripper at the
same angle. A locked axis stays exactly where it was (to well under 0.1 mm in the model), whatever
the sticks do. If the target is out of reach or a joint would hit its limit, the arm stops and the
overlay shows `[LIMIT]`, instead of drifting off the line.

**Speeds** at full stick:

| Preset | Joint | Cartesian | Pitch / roll |
|---|---|---|---|
| coarse | 34 deg/s | 60 mm/s | 46 deg/s |
| fine | 8.6 deg/s | 10 mm/s | 11 deg/s |
| ultra-fine | 1.7 deg/s | 2 mm/s | 2.9 deg/s |
| step | 0.5 deg per flick | 1 mm per flick | 0.5 deg per press |

The stick has a deadzone and a squared response, so small deflections are much slower than full
deflection. In **step** mode each flick of a stick (or D-pad press) moves exactly one increment and
stops; holding the stick does not repeat.

The viewer shows the target tool point as a green dot and, in Cartesian mode, dotted lines along
the axes that are free to move (red X, green Y, blue Z).

The arm has 5 joints, so the gripper can't take any orientation: Cartesian mode controls
position, pitch and roll, but not yaw (yaw follows from where the arm points).

## Layout

- `precisecontrol/gamepad.py`: SDL GameController input (Xbox, PlayStation and Switch pads share one layout)
- `precisecontrol/jog.py`: pendant logic. Pure: PadState in, joint target out, no hardware
- `precisecontrol/kinematics.py`: tool point FK and (x, y, z, pitch) IK on the MuJoCo model
- `precisecontrol/sim.py`: MuJoCo twin, viewer with status overlay
- `precisecontrol/__main__.py`: control loop at 100 Hz
