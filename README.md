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

## Run

Uses the venv and MuJoCo model already in `~/Projects/SO_ARM101_Simu` (mujoco, pygame).

```bash
cd ~/Projects/Precise_Control
PY=~/Projects/SO_ARM101_Simu/.venv/bin/python
$PY -m precisecontrol.gamepad --learn  # 0. generic USB pad? map it once (see below)
$PY -m precisecontrol.gamepad        # 1. check your controller: sticks and buttons print live
$PY -m precisecontrol                # 2. jog the simulated arm with the controller
$PY -m precisecontrol --demo         #    no controller? scripted inputs
$PY -m unittest discover -s tests -t .   # tests, no hardware needed
```

## Dashboard

```bash
$PY -m precisecontrol --dashboard                 # then open http://localhost:8766
$PY -m precisecontrol --real armed --dashboard
```

One page with the 3D twin (drag to orbit, scroll to zoom), a big state banner (ENABLED / IDLE /
POSITION LOCKED / E-STOP), the mode and speed, **what you are controlling** (the selected joint, or the
tool point), the X/Y/Z lock badges, the tool point (target vs real, mm), every joint as a bar between
its limits (green line = target, orange dot = measured, the selected joint highlighted), the events
and faults, and a cheat sheet of the controls. It is read-only and works offline (three.js is
vendored). `--dashboard-host 0.0.0.0` makes it reachable from another computer on your network.

![Dashboard](docs/img/dashboard.png)

## The real arm

Do these in order the first time.

```bash
# 1. Mirror (read-only, nothing is written to the servos). Move the arm by hand:
#    the twin must move the same way. If a joint goes the wrong way or is offset, stop here.
$PY -m precisecontrol --real mirror

# 2. Armed: torque on, the arm holds where it is, then follows the gamepad.
#    You type ARM to confirm. Start in JOINT mode, speed "fine", and small moves.
$PY -m precisecontrol --real armed
```

Options: `--port /dev/ttyACM0`, `--calib <LeRobot follower json>` (default: `khanh_follower.json` in
the LeRobot cache), `--zero A|B` (servo zero convention, see `so101lab/calib.py`; default A, which
matches the new-calib model), `--release-on-exit` (torque off at the end; support the arm first).
By default the arm keeps holding its pose when the program ends.

In armed mode the twin shows the arm's **measured** pose. The green dot is where you asked the
tool to go, the orange dot is where the real tool is.

**Safety layer** (`precisecontrol/robot.py`), on top of the deadman and E-STOP:

- the goal sent to the servos moves at most 60 deg/s per joint, whatever the jog asks
- goals stay inside each servo's calibrated range, minus ~2 deg
- the goal never leads the measured pose by more than 10 deg (30 deg for the gripper), so a blocked joint can't build up a big push
- releasing RB stops the arm at once (the goal is frozen where it is)
- **tracking watchdog**: a joint more than 8 deg behind its goal for 0.3 s (blocked, collision,
  overload) stops the arm where it is, goes to E-STOP and logs a `FAULT tracking` event. Start clears it
  and re-syncs to the real pose. The gripper is exempt, because it's meant to stall on an object.
- a lost USB link (20 failed reads in a row) stops the run

## Extension hook: failure detector -> gamepad handoff

Not wired to anything yet. `Controller.set_external(q)` lets another source (teleop, a policy)
drive the target, and `Controller.handoff(reason)` is what a runtime failure detector calls: the
external source stops, the arm holds where it is, and the gamepad has control. Pressing RB also takes
over at any time. The `source` column of the run log says who was driving each tick.

## Run log

Every run writes `logs/<time>_<sim|mirror|armed>.csv`, one row per 10 ms tick: jog mode, speed,
axis lock, deadman, position lock, E-STOP, reach limit, events (faults, E-STOP), then the target
the operator asked for, the goal sent to the servos and the measured pose for all 6 joints (rad),
and the commanded tool point (m, rad). It's meant as input for the failure-detection work, with the
operator's intent next to what the arm did. `--no-log` turns it off.

Another model path: `--model path/to/scene.xml` or `PRECISE_MODEL=...`.

## Your controller

Xbox, PlayStation and Switch Pro pads work as they are. Generic USB pads (the PS2-style ones with
buttons 1-4, SELECT, START and an ANALOG switch) report their buttons as plain numbers, so map yours once:

1. Turn **ANALOG on** (LED lit). Without it the sticks act like a D-pad.
2. `$PY -m precisecontrol.gamepad --learn` and follow the prompts: press R1, L1, R2, L2, the four
   face buttons, SELECT, START, the D-pad, then push each stick up and right. Wait 10 s to skip one.
3. `$PY -m precisecontrol.gamepad` shows what the program reads. Pushing a stick up should give a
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

- `precisecontrol/gamepad.py`: SDL GameController input (Xbox, PlayStation and Switch pads share one layout)
- `precisecontrol/jog.py`: pendant logic. Pure: PadState in, joint target out, no hardware
- `precisecontrol/kinematics.py`: tool point FK and (x, y, z, pitch) IK on the MuJoCo model
- `precisecontrol/sim.py`: MuJoCo twin, viewer with status overlay
- `precisecontrol/robot.py`: Feetech bus, LeRobot calibration, the safety layer (`ArmBridge`)
- `precisecontrol/controller.py`: one tick of gamepad -> jog -> arm -> twin, the run log
- `precisecontrol/dashboard.py`, `precisecontrol/web/`: the dashboard server and page
- `precisecontrol/__main__.py`: command line and the 100 Hz loop
