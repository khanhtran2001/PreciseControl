# PreciseControl: project plan (v4, draft for review)

_2026-12-23. Replaces v3 (2026-12-18). Status words used below: **asked** = khanh asked for it;
**proposed** = Claude's suggestion, khanh said "ok" to the list but has not confirmed it one by
one; **open** = still to decide (section 11). How we learn while building: `docs/LEARNING.md`.
Screen mockup: https://claude.ai/artifact/KG4MeznsQSQp7a5zNQESmH (jog + calibration screens)._

## 1. Goal

Control the SO-ARM101 in **small, exact moves with a gamepad**, beside teleoperation, and
**always see on screen what the arm is doing and why**. Every run is logged for the
runtime-failure-detection research.

## 2. What we want

| # | Want | Status |
|---|---|---|
| W1 | Several control modes like a FANUC pendant, easy to switch: JOINT, Cartesian, axis lock, position lock | asked |
| W2 | Cartesian in three frames: WORLD (base), TOOL (gripper), USER (a frame taught with 3 points) | proposed |
| W3 | CRANE as an extra mode: turn, reach, height (was "CYLINDER") | proposed |
| W4 | JOINT = "D-pad selects, stick moves"; after a switch the stick must return to centre first | proposed |
| W5 | A live simulation that mirrors the real arm | asked |
| W6 | A clear UI, planned before it is built: the arm, the active mode, what you control, why it isn't moving | asked |
| W7 | A calibration screen with live motor positions | asked |
| W8 | One saved profile per arm (SO-ARM101 only at first), so another arm can be added | proposed |
| W9 | Hands stay on the pad; the screen is for glancing, with screen buttons as bounded single steps | proposed |
| W10 | You understand each part, step by step | asked |
| L1 | Later: keyboard control (the design must allow it now) | asked |
| L2 | Later: the failure detector hands control to the gamepad | asked |
| L3 | Later: Isaac Sim on the dnn15 GPU server | asked |

## 3. Approaches considered

| Approach | Idea | Trade-off |
|---|---|---|
| A. Extend today's `Jogger` | add frames and buttons inside `jog.py`, which reads the pad directly | quickest, but every new input (screen, keyboard, detector) means touching jog logic; hard to test one mode alone |
| **B. Commands + mode modules (recommended)** | every input becomes the same small commands; one control core keeps the state; each mode is a small module that turns a command into a new target | one new layer to build first; after that a keyboard, a new mode or a new arm is an addition, not a rewrite; each mode is testable and learnable on its own |
| C. ROS 2 nodes | each part a node, topics between them | the standard in industry, but ruled out for now (stack decision 2026-12-18) and heavy to learn at the same time |

**B** fits L1 and L2 directly (they are just more input sources) and fits W10 (one small idea per module).

## 4. The system in one picture

_How the modules plug together is in `docs/DESIGN.md` (2026-12-25, draft). Its section 10 lists three
proposed changes to this plan._

```
 INPUTS (each turns raw input into Commands)
   PadInput (R1 deadman, sticks, D-pad)   ScreenInput (buttons, bounded steps)
   KeyboardInput (later)                  ExternalSource (policy / failure detector, later)
            │ Command(kind, args, source, time)
            ▼
 ARBITER: who may drive now (pad over screen over external), deadman rules, stick-centre rule
            ▼
 CONTROL CORE (pure logic, no hardware)
   JogState: coord, user frame #, override, axis lock, selected joint, position lock, E-STOP
   Modes:  JointMode · CartesianMode(frame = WORLD | TOOL | USER n) · CraneMode
           each: apply(command, state, q_target, dt) → new q_target, or a refusal reason
   Kinematics (FK/IK) on the profile's model
            ▼ q_target
 SAFETY BRIDGE (the only writer): deadman, speed cap, range clip, lead cap, watchdog, torque limit
            ▼ q_goal
 BACKEND (same interface for both): SimBackend (MuJoCo) | FeetechBackend (real servos)
            ▲ q_measured, counts, load, faults
 TWIN: MuJoCo model always shows q_measured
            ▼
 RobotState snapshot (30 Hz) ──► UI (browser: jog screen, calibration screen) + viewer overlay
                              └► RunLog (CSV per run)

 ARM PROFILE (one per arm): model, joint names, servo IDs, calibration, limits, home, tool point
```

Five rules hold everything together:

1. **Everything is a Command.** A pad stick, a screen button and (later) a key all produce the
   same commands, so the control core never knows or cares where a command came from. Adding
   the keyboard = writing `KeyboardInput` and a key map.
2. **One control core holds the state**, and each mode is a separate small module.
3. **Everything arm-specific lives in the profile.** No joint name, length or servo ID in code.
4. **One safety bridge is the only path to the motors.** The simulation can take the real arm's
   place behind the same backend interface.
5. **The UI only shows RobotState and sends Commands.** It never computes its own numbers; a
   command can be refused, and the refusal reason is shown (`why_idle`).

## 5. Commands (the vocabulary)

| Command | Args | Notes |
|---|---|---|
| `jog` | axis, value, kind = `speed` (stick, -1..1) or `step` (±1) | axis = J1..J5 in JOINT, X Y Z P R in Cartesian, TURN REACH HEIGHT in CRANE |
| `gripper` | value | works even with position lock on |
| `select_joint` | +1 / -1 / index | JOINT only; arms the stick-centre rule |
| `set_coord` | next / name | JOINT → WORLD → TOOL → USER → (CRANE) |
| `set_user_frame` | n | which taught frame USER uses |
| `set_override` | up / down / level | VFINE · FINE · 1 · 5 · 10 · 25 · 50 · 100 % |
| `set_lock` | next / name | FREE, X ONLY, Y ONLY, Z ONLY, XY PLANE (Cartesian only) |
| `position_lock` | on / off | freeze the arm, gripper still works |
| `estop` / `clear_estop` | | clearing re-syncs the target to the measured pose |
| `home`, `teach_point`, `go_to` | name / pose | from v3, kept |
| `teach_user_frame` | n, step 1-3 | records origin, +X point, XY-plane point |

Each command carries its `source` and time, and goes into the run log, which gives the failure
research a clean record of *intent*.

**Rules in the arbiter (proposed):** nothing moves without a deadman (pad R1). Screen steps are
bounded single steps (≤ 5 mm or 2°, open decision 11.2). Mode, frame and lock changes are refused
while a jog is active (FANUC does the same), and the reason is shown. After `select_joint` the
stick must return to centre before the new joint moves (fixes today's jump, `jog.py`
`_jog_joint`). Lost pad or lost arm → hold + E-STOP.

## 6. Modes

| Mode | What one axis means | How it works |
|---|---|---|
| **JOINT** | J1..J5: one joint turns | target[j] += speed·dt (or one step) |
| **WORLD** | X Y Z along the fixed base axes; P = tool pitch; R = wrist roll | Cartesian core with the base frame |
| **TOOL** | X along the jaws, Y sideways, Z the tool normal | Cartesian core with the tool frame, **frozen at the start of each jog** so the axes don't drift while you move |
| **USER n** | X Y Z along a frame you taught on a table or part | Cartesian core with the taught frame |
| **CRANE** (proposed) | TURN (pan), REACH (out/in), HEIGHT (up/down) | cylindrical coordinates around the base axis, then IK |

**One Cartesian core for WORLD, TOOL and USER:** take the commanded velocity in the frame,
rotate it into base coordinates, apply the axis-lock mask, add it to the reference pose, solve
IK (damped least squares, today's `kinematics.py`). The frames differ only in one rotation (and
an origin for USER). That makes three modes one algorithm to learn and test.

**What 5 joints can't do:** a full tool pose needs 6 numbers; this arm has 5 joints. Cartesian
modes control X, Y, Z and pitch with J1-J4, and roll with J5. Yaw (FANUC's W) can't be chosen
freely, so the screen shows it as unavailable, not hidden.

**Speed: the override ladder** (proposed, replaces the 4 presets). VFINE and FINE are steps (one
stick flick or button press = one increment); 1-100 % scale the stick speed, capped on the real
arm. The pad's L1 steps through the ladder.

**Servo drive mode** (position / velocity / PWM, the STS3215 Operating_Mode) is a bridge setting
chosen before arming, never a jog mode. v1 uses position only; the slot exists for experiments.

## 7. Arm profile and calibration

**Profile** (proposed): `profiles/so101.json` with model path, joint names and order, servo IDs
and model numbers, calibration file, joint limits, home pose, tool-point site, supported modes.
You pick the profile at connect; the program refuses to arm if the servos don't match it (IDs,
model numbers, calibration date).

**Calibration** (W7, builds on v3's twin check): per joint, zero, sign and range, starting from
LeRobot's file, verified by hand, saved per arm. The **calibration screen** (mockup) shows:
step list, one big instruction ("Lean the upper arm FORWARD"), the arm with the joint to move
highlighted, and a live table of all 6 motors: counts, a 0-4095 bar with the calibrated range,
model angle, sign, how far it moved since the step began, and a red warning if a joint you did
not ask for moves (ID mix-up).

## 8. Interface

Screens (mockup): **Jog** and **Calibration**, in the browser, fed only by RobotState.

Jog screen:
- **Top bar:** connection, arm mode (sim / read-only / armed), input sources (Pad, Screen,
  Keyboard later), link to Calibration, E-STOP.
- **Pendant status line**, always visible, big: `COORD · selected joint or frame · override ·
  lock · why it isn't moving`. Dark when ready, red on E-STOP.
- **3D view** (largest area): solid arm = measured; green = target (ghost arm in JOINT, dot in
  Cartesian, proposed); selected joint glows with a rotation arrow; in Cartesian the active
  frame's axes are drawn at the tool (or at the USER frame's origin on the table), locked axes
  grey and dashed; a HOLD ring for position lock. Camera buttons: side, top, gripper close-up.
- **Right column:** COORD selector, override ladder, axis lock, jog buttons whose labels change
  with the frame, position lock, R1 state, tool point readout, servo drive mode (read-only).
- **Joint table:** measured, target, position in range; the selected joint highlighted.
- **Last command** line: what was sent, from which source, and whether it was refused.

The MuJoCo window overlay shows the same status line, from the same `labels.py` text.

## 9. RobotState (additions to v3's contract)

`coord`, `user_frame`, `override`, `lock`, `selected_joint`, `stick_centre_pending`,
`inputs` (which sources are connected), `owner` (who drives now), `last_command` (+ result or
refusal), `profile` (name, checks passed), `calibration` (source, date, per-joint sign/zero),
`frame_axes` (origin + axes of the active frame, for the 3D view), `servo_drive_mode`.

## 10. Build order

Each milestone has learning cards in `docs/LEARNING.md` (M0 already written).

| # | Milestone | Where | Learn |
|---|---|---|---|
| M0 | Understand today's code (model, FK, Jacobian, IK, servo bus) | reading | kinematics first |
| M1 | Profile + calibration + live twin (read-only), calibration screen v1 | at the arm, torque off | counts → radians, verification |
| M2 | RobotState, Command layer, arbiter, UI shell (status line, 3D view, joint table) | sim | single source of truth, command pattern |
| M3 | JOINT mode through commands (pad + screen), stick-centre rule, `why_idle` | sim | jog = integrating a speed |
| M4 | Cartesian core: WORLD + axis lock + override ladder | sim | frames, Jacobian, DLS IK |
| M5 | Drive the real arm (JOINT, WORLD) through the bridge: arm/disarm, torque limit | at the arm | safety layers, PID and steady-state error |
| M6 | TOOL, USER (teach 3 points), CRANE | sim, then arm | rotations, frame teaching, cylindrical coordinates |
| M7 | Keyboard input, research hooks (labelled faults, export), failure-handoff hook | - | external sources, run logs as data |

The screen grows with each milestone: whatever a milestone adds appears in RobotState and on the
jog screen in the same milestone.

## 11. Open decisions

1. Confirm the proposed items W2-W4, W8, W9 and the override ladder.
2. Screen steps without holding R1: allowed up to 5 mm / 2°, or always R1? (before M3)
3. Default torque limit when armed: 50 %? (before M5)
4. Home pose: one you set by hand and save? (before M3)
5. Keep the MuJoCo window, or dashboard only once M2 works? (before M2)
6. Ghost arm vs dot for the target: keep "auto" (ghost in JOINT, dot in Cartesian)? (before M2)

## 12. What happens to today's code

The skeleton is in place (2026-12-23): every module above has its file, and today's program still
runs. Files marked "empty" hold only the contract; the maths in them is khanh's to write.

| Now | Becomes |
|---|---|
| `today/jog.py` `Jogger` (reads the pad, owns buttons and modes) | `inputs/pad.py`, `core/`, `modes/joint.py`, `modes/cartesian.py` (empty) |
| `today/controller.py` (separate sim / mirror / armed branches) | `core/control.py` and `app.py`, one loop over the sockets in `contracts/ports.py` |
| `today/calibration.py` (armed path, 4095 counts) | `arm/calib.py`, which the twin already uses |
| `kinematics.py`, `sim.py`, `twin.py`, `runlog.py` | kept; geometry comes from the profile later |
| `arm/bridge.py`, `arm/feetech.py`, `arm/connection.py` | kept (the bridge stays the only writer of goals) |
| `ui/dashboard.py`, `ui/web/` | kept as the web server; pages rebuilt in M2 from `contracts/state.py` |
| branches `wip/modes-and-port`, `wip/digital-twin` | read for ideas in M4/M6, not merged as they are |

`tests/test_skeleton.py` checks the layers: a module imports only the contracts, and only `arm/`
writes to the servos.
