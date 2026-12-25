# PreciseControl

Precise, pendant-style jog control for the **SO-ARM101** with a game controller, and a live
MuJoCo twin. Teleoperation is good for complex motions. This is for the small, exact ones:
moving straight up by 2 mm, along a single axis, or holding position while you close the gripper.

## Status

| Step | What | State |
|---|---|---|
| 1 | Simulation twin driven by the gamepad (joint jog, speeds, deadman, position lock, e-stop) | done |
| 2 | Jog modes: Cartesian X/Y/Z with axis lock, tool pitch, step jog | done |
| 3 | Real SO-ARM101 mirrored live with the simulation (mirror check, armed jog, safety, run log) | done |
| 4 | Control dashboard (3D twin, mode, selected joint, axis locks, angles, events) | done |
| M1 | Digital twin, read-only (calibration, bus, connection, live twin, check, verify): see `docs/TASKS.md` | in progress |

## Setup (once)

```bash
cd ~/Projects/Precise_Control
bash setup_env.sh            # creates .venv (Python 3.12, uv if you have it) and installs everything
source .venv/bin/activate    # then `python` below is this project's env
```

Dependencies are in `pyproject.toml` (also `requirements.txt`): numpy, mujoco, pygame,
feetech-servo-sdk. The SO101 MuJoCo model is read from `~/Projects/SO_ARM101_Simu/SO101/scene.xml`
(change with `--model` or `PRECISE_MODEL`).

## Run

```bash
python -m precisecontrol.inputs.gamepad --learn   # 0. generic USB pad? map it once (see below)
python -m precisecontrol.inputs.gamepad           # 1. check your controller: sticks and buttons print live
python -m precisecontrol                   # 2. jog the simulated arm with the controller
python -m precisecontrol --demo            #    no controller? scripted inputs
python -m unittest discover -s tests -t .  # tests, no hardware needed
```

Another model path: `--model path/to/scene.xml` or `PRECISE_MODEL=...`.

## Digital twin (Milestone 1)

The real arm's motor positions drive the MuJoCo model, joint by joint, read-only.

**Calibration** (`precisecontrol/arm/calib.py`). One rule for every joint, gripper included:

    q_model = sign * (counts - zero) * 2*pi/4096 + offset

Defaults come from the LeRobot file (`~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json`):
zero = middle of the calibrated range (convention A), sign +1, and for the gripper zero =
`range_min` (jaws closed) with offset -10 deg (the model's closed limit). Once the guided twin
check has run, its measured values are saved to `~/.config/precisecontrol/twin_calibration.json`
and used instead. Going back to counts is always clipped to the calibrated range minus 20 counts.

**Servo bus** (`precisecontrol/arm/feetech.py`). `--port auto` (the default) finds the arm's serial
port: the only entry in `/dev/serial/by-id/`, else `/dev/ttyACM*` / `/dev/ttyUSB*`. With no port
or several ports it stops with a message saying what to do. Read-only helpers: `ping_all()`
(servos that don't answer), `read_torque_enabled()`, `read_counts()` (returns None instead of
raising when the USB cable is pulled). Check your port:

```bash
python -c "from precisecontrol.robot import find_port; print(find_port())"
```

**Connection** (`precisecontrol/arm/connection.py`). States `DISCONNECTED`, `CONNECTED`, `LOST`,
each with a one-line reason (no port, "servo power on?", servos [3] missing, torque ON so the arm
can't be moved by hand, ...). 20 failed reads in a row -> `LOST` ("USB unplugged" or "no answer,
power off?"); it retries every second and goes back to `CONNECTED` by itself, no restart.
Ctrl+Z is refused (a suspended program can't watch the arm); Ctrl+C, SIGTERM and SIGHUP exit
cleanly. The only write is torque OFF, and only after you confirm.

**Live twin** (`precisecontrol/twin.py`, read-only):

```bash
python -m precisecontrol.twin                 # MuJoCo window follows the real arm
python -m precisecontrol.twin --torque-off    # first offers to switch torque off (asks you to hold the arm, type OFF)
python -m precisecontrol.twin --headless      # no window: prints the angles twice a second
```

The overlay shows the arm state and its reason, then per joint: raw counts, model degrees,
`OUT OF MODEL RANGE` if past the model's joint limit, `(last seen)` while LOST, and where the
calibration came from. Options: `--port`, `--model`, `--ignore-saved` (LeRobot defaults instead
of the saved twin calibration). Ctrl+Z is refused; Ctrl+C or closing the window prints
`Disconnected.`

## Your controller

Xbox, PlayStation and Switch Pro pads work as they are. Generic USB pads (the PS2-style ones with
buttons 1-4, SELECT, START and an ANALOG switch) report their buttons as plain numbers, so map yours once:

1. Turn **ANALOG on** (LED lit). Without it the sticks act like a D-pad.
2. `python -m precisecontrol.inputs.gamepad --learn` and follow the prompts: press R1, L1, R2, L2, the four
   face buttons, SELECT, START, the D-pad, then push each stick up and right. Wait 10 s to skip one.
3. `python -m precisecontrol.inputs.gamepad` shows what the program reads. Pushing a stick up should give a
   positive number, and R1 should show `rb`.

The mapping is saved in `~/.config/precisecontrol/pad.json` and used from then on.

On the PS2-style pad: **R1 = deadman**, 1 (top) = Y, 2 (right) = B, 3 (bottom) = A, 4 (left) = X,
L1 = LB, R2/L2 = RT/LT, SELECT = Back (E-STOP), START = Start. Its L2/R2 are on/off buttons, so the
gripper speed follows the speed preset (coarse 86 deg/s, fine 34, ultra-fine and step 10).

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

The numbers are the modules in `docs/PLAN.md`; how they plug together is in `docs/DESIGN.md`. "Empty" files hold only the contract, to be filled in.

```
precisecontrol/
  __main__.py          the program that runs today
  contracts/           the sockets between modules: commands, state, ports (docs/DESIGN.md)
  app.py               the socket board: one loop that joins the modules
  inputs/       (1)    gamepad.py reads the pad;  pad.py, screen.py -> commands (empty)
  core/         (2)    arbiter.py, control.py (empty)
  modes/        (3)    joint.py, cartesian.py (WORLD/TOOL/USER), crane.py (empty, yours to write)
  kinematics.py (4)    joint angles <-> tool position
  arm/bridge.py (5)    safety: the only path from a target to the motors
  arm/          (6)    feetech.py (servo bus), connection.py, calib.py
  sim.py, twin.py (7)  the MuJoCo model; the live twin of the real arm
  ui/           (8)    dashboard.py (web server) and web/ (pages, view3d.js)
  runlog.py     (9)    one CSV row per tick
  profile.py   (10)    everything specific to one arm: profiles/so101.json
  today/               the code that runs now, replaced piece by piece
```
