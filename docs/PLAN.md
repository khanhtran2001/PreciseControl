# PreciseControl: project plan

_Draft v2 for review, 2026-12-18: modules in build order, real-to-sim match first. Nothing below is built until you agree. Edit freely._

## 1. Goal

A second way to drive the SO-ARM101, beside teleoperation: **precise, pendant-style jogging with a
game controller**, with the arm mirrored live in MuJoCo and a clear interface that always shows
what you are controlling.

- Teleop is for big, complex motions. PreciseControl is for small, exact ones: straight down
  2 mm, along one axis only, hold position while the gripper closes.
- It should feel like an industrial teach pendant: modes, frames, axis locks, speed override,
  deadman, E-STOP, teach points.
- Every run is logged (operator intent vs command vs measured) so it feeds the runtime
  failure-detection research.

**Out of scope for now** (later extensions, section 8): failure detector handing control to the
gamepad, policy/teleop arbitration, Isaac Sim / the dnn15 GPU server.

## 2. Where things stand (honest)

| Part | Built | Verified how | Verified on your machine / arm? |
|---|---|---|---|
| Joint jog, speeds, deadman, position lock, E-STOP, home | yes (main) | unit tests + sim | sim only, not with your pad yet |
| Cartesian BASE jog, axis locks, pitch hold, step mode | yes (main) | unit tests + sim | no |
| Real arm: mirror (read-only), armed, safety layer, run log | yes (main) | tests with a fake servo bus | mirror runs and shows live angles; armed started but never moved (see gaps) |
| Dashboard (3D twin, state, joints, events) | yes (main), read-only | headless browser screenshot | not confirmed by you |
| Own venv (`setup_env.sh`) | yes (main) | ran on your machine, 41 tests pass | yes |
| Generic pad mapping wizard | yes (main) | unit tests | ran, but the saved mapping is wrong |
| TOOL/CYLINDER frames, teach points, go-to XYZ, dashboard step API, port auto-detect, torque limit | branch `wip/modes-and-port` | unit tests | no, parked until this plan is agreed |

## 3. Known gaps and problems

| # | Problem | Cause | Fix |
|---|---|---|---|
| G1 | Armed mode: torque on, nothing moves | program was stopped with Ctrl+Z (state "T"), and the pad mapping is wrong | `fg`/restart; fix the wizard (G2) |
| G2 | Wizard can save a bad mapping (right stick on the left stick's axis, Y on D-pad up) | it allows one input to be bound twice, and accepts the first thing that moves | refuse duplicates, confirm each binding, show a live test screen at the end. Also: your pad is known to SDL ("USB Gamepad" 0810:0001), so offer SDL's mapping first |
| G3 | Mirror looks "broken" because nothing moves | mirror is read-only by design, not said on screen | big banner: "MIRROR: read-only, run --real armed to move" |
| G4 | "Why isn't it moving?" is invisible | no live input display, labels say RB not R1 | live pad row (R1 held? sticks?) in viewer + dashboard, PS-style labels, one-line reason when idle |
| G5 | Port errors are cryptic (`/dev/ttyACM0` missing) | fixed port | auto-detect (`/dev/serial/by-id`), clear message (on WIP branch) |
| G6 | No force limit | servos run at their default max torque | `--torque-limit` % (on WIP branch). Decide the default (section 7) |
| G11 | No proper connect / disconnect; Ctrl+Z froze the program with torque on | lifecycle not designed | section 4.5, built in M1 (read-only part) and M4 (armed part) |
| G7 | VS Code "not responding" while the viewer runs | likely the viewer redrawing every 10 ms plus a terminal flooded/stopped | redraw the viewer at 30 Hz, measure CPU |
| G8 | Twin vs real alignment unchecked | zero convention A/B, joint signs and gripper mapping never confirmed on this arm | M1: twin check tool, per-joint calibration file |
| G9 | Dashboard can only watch | first version was read-only | control panel (M3) |
| G10 | Home = middle of every range (arm stretched out) | placeholder | a safe "ready" pose you choose, saved in config |

## 4. Requirements

### 4.1 Control modes

| Mode | What moves | Inputs |
|---|---|---|
| JOINT | one selected joint | left stick ↕, D-pad ◀ ▶ selects J1..J5 |
| CARTESIAN · BASE | tool point in X/Y/Z of the base, pitch held | left stick X/Y, right stick Z |
| CARTESIAN · TOOL | along the gripper (approach), sideways, tool normal | same sticks |
| CARTESIAN · CYLINDER | reach, swing around the base, height | same sticks |
| Wrist | pitch (D-pad ▲ ▼), roll (right stick ↔) | in every Cartesian frame |
| Axis lock | FREE, one axis only, or a plane, in the current frame | button 4 cycles |
| Speed | coarse / fine / ultra-fine / step (1 mm, 0.5°) | L1 cycles |
| Position lock | freeze the arm, gripper still works | button 2 |
| Teach points | save pose, go back to it in a straight line | START saves; dashboard lists them |
| Go-to | type X/Y/Z (mm) and go, only while R1 is held | dashboard |

Open question: is CYLINDER useful to you, or should it be dropped to keep things simple?

### 4.2 Interface

- **Pad**: works out of the box with your PS2-style pad; labels on screen use its names
  (R1, L1, 1-4, SELECT, START).
- **Dashboard** (browser, one page): state banner with the *reason* when idle, mode + frame,
  what is being controlled, lock badges, tool point target vs real, joint bars, live pad inputs,
  events/faults, teach-point list.
- **Dashboard controls (new)**: click mode/frame/speed/lock, ±1 mm / ±0.1 mm step buttons, go-to
  XYZ, save/go/delete teach points, E-STOP button. Rule: any web action that moves the real arm
  needs R1 held on the pad, except single steps ≤ 5 mm, which are bounded and run at "fine".
  (Decide in section 8.)
- **MuJoCo viewer**: optional (`--no-viewer`); the dashboard is the main interface.

### 4.3 Safety (must hold in every mode)

1. Nothing moves without the deadman (R1), except bounded dashboard steps.
2. E-STOP on SELECT and on the dashboard; clearing it re-syncs to the measured pose (no jump).
3. Command speed cap (60°/s per joint), calibrated-range clip, max lead 10° (gripper 30°).
4. Tracking watchdog: >8° behind for 0.3 s → hold where it is, E-STOP, logged fault.
5. Torque limit set at arm start (default to agree on).
6. Lost pad or lost USB → hold position.
7. Mirror never writes to the servos. Armed needs the typed `ARM` confirmation.
8. On exit the arm keeps holding (torque stays on) unless `--release-on-exit`.

### 4.4 Logging (for the research)

One CSV per run, 100 Hz: who drives (gamepad / external), mode, frame, speed, lock, deadman,
E-STOP, events, target / goal / measured per joint, tool point. Teach points saved with the run.

### 4.5 Connect and disconnect

A small state machine, shown on screen and in the log:
`DISCONNECTED -> CONNECTING -> CONNECTED (read-only) -> ARMED (torque on) -> DISCONNECTING -> DISCONNECTED`, plus `LOST`.

- **Connect**: find the port (by-id, auto), open it, ping all 6 servo IDs, check the
  calibration file matches (IDs, ranges) and that the read pose is inside the calibrated range.
  Any failure gives one clear reason (no port, no power, missing servo N, wrong calibration).
  Connecting never turns torque on.
- **Arm** (separate step, typed/clicked confirmation): set torque limit, goal = present pose, torque on.
- **Disarm**: stop motion, hold, then torque off only if you choose ("hold" vs "release, support
  the arm"). Asked on screen, not silent.
- **Disconnect**: disarm first, close the port cleanly.
- **Unplug / power loss mid-run (LOST)**: detected within ~0.2 s (failed reads), jog stops,
  E-STOP, banner says "arm lost". When it comes back: **reconnect without restarting** the
  program, re-read the pose, re-sync the twin, stay disarmed until you arm again.
- **Program exit**: Ctrl+C, closing the window, a crash or SIGTERM all go through the same safe
  disconnect. **Ctrl+Z** (suspend) is caught and refused with a message, because a suspended
  program can't stop the arm while torque stays on. If the program dies without cleanup, the
  servos only hold their last goal; they never keep moving.
- Connect / arm / disarm / disconnect are also buttons on the dashboard.

## 5. Modules, in build order

Each module is finished and checked on the real arm before the next one starts.

| # | Module | Job | Depends on | Exists today |
|---|---|---|---|---|
| 1 | `sim` | load the SO101 MuJoCo model, set/show a joint pose, viewer | - | yes |
| 2 | `calib` | servo counts ↔ model radians, per joint: zero offset, direction sign, scale; gripper mapping | LeRobot calibration json | partly (in `robot.py`, signs unverified) |
| 3 | `servo_bus` + `connection` | connect / disconnect / reconnect lifecycle (section 4.5), read present positions from the 6 STS3215 servos, port auto-detect | port | read part only |
| 4 | `twin` (mirror) | real positions → calib → sim pose, live at 50-100 Hz, plus a check tool | 1, 2, 3 | yes, but never validated |
| 5 | `gamepad` | read the pad, map buttons (wizard without duplicates, SDL mapping for known pads) | - | yes, wizard buggy |
| 6 | `jog` | modes, frames, locks, speeds, teach points: pad → joint target (pure logic) | 1, 5 | yes + WIP branch |
| 7 | `kinematics` | tool point FK / IK on the model | 1 | yes |
| 8 | `arm_bridge` | write goals safely: deadman, speed cap, range clip, lead cap, watchdog, torque limit | 2, 3 | yes, untested on the arm |
| 9 | `dashboard` | the interface: status, reasons, controls | all | read-only version |
| 10 | `runlog` | CSV of intent / command / measured | 4, 6, 8 | yes |

## 6. Milestones and acceptance tests

**M1. Real-to-sim match (first)**: when a motor moves, the sim moves the same way.
- Read-only only: torque off, you move the arm by hand. Nothing is ever written to the servos.
- A `twin check` tool that, joint by joint, asks you to put the joint at known positions
  (both ends of its range and the middle, plus the marked zero pose), and records
  raw counts, the model angle and the twin's angle.
- From that: confirm or fix per joint the **zero offset** (convention A = middle of the calibrated
  range, or B = 2047), the **direction sign** (+1/-1), and the **scale** (4096 counts per turn), and the
  gripper's open/closed mapping. Result saved to a `twin_calibration.json`, not hard-coded.
- Live mirror view with real-vs-sim numbers per joint on screen.
- *Accept:* for each of the 5 arm joints, at 3 positions, the twin angle is within **2°** of the real
  one (checked against a protractor or the arm's own limits); moving any one joint by hand moves only
  that joint in the twin, in the same direction; the gripper reads closed/open correctly; the tool
  point in the twin is within ~10 mm of a measured point on the table.

- Includes the connect / disconnect lifecycle from 4.5 in read-only form: connect with clear
  reasons, unplug and replug the USB or the servo power mid-run and the twin recovers without a
  restart, Ctrl+C / Ctrl+Z / closing the window exit cleanly.
- *Accept (connection):* unplug USB while running → "arm lost" within 1 s; replug → twin live
  again within 3 s, no restart; Ctrl+Z prints a refusal and keeps running.

**M2. Gamepad that works on your pad**
- Fixed wizard (no duplicate bindings, confirm each, live test at the end), SDL mapping offered
  for your "USB Gamepad"; on-screen labels R1, L1, 1-4, SELECT, START; live pad row.
- *Accept:* the check screen shows every button and both sticks correctly, sim only.

**M3. Jog the twin (sim only)**
- All modes from 4.1, in the sim, driven by the pad; reasons shown when not moving.
- *Accept:* you can do each mode and lock in the sim and the screen always says why it isn't moving.

**M4. Drive the real arm**
- `arm_bridge` with torque limit, on top of the M1 calibration. Start in JOINT mode, fine speed.
- Arm / disarm (hold or release) / disconnect as explicit steps, and LOST while armed → E-STOP.
- *Accept:* R1 + left stick moves J2 smoothly on the real arm and the twin follows within 2°;
  releasing R1 stops it at once; SELECT stops it; Z-only lock moves 20 mm down with < 1 mm X/Y drift;
  step mode 10 × 1 mm = 10 ± 0.5 mm.

**M5. Control-panel dashboard**
- Clickable mode/frame/speed/lock, step buttons, go-to XYZ, teach points, E-STOP button.
- *Accept:* a full pick-and-place approach done from the dashboard + R1 only.

**M6. Research hooks**: run log reviewed against what the failure detector needs.

## 7. Order

M1 → M2 → M3 → M4 → M5 → M6. M1, M2 and M4 need you at the arm (I can't press buttons or move
the arm by hand); I prepare each check as one command with clear prompts.

## 8. Decisions needed from you

0. M1 first, as you said: OK to start with the read-only twin check tool?
1. Default torque limit when armed: 50 %? (lower = safer, but may sag under gravity)
2. Dashboard steps without R1 (≤ 5 mm, at fine speed): allowed, or always require R1?
3. Keep the CYLINDER frame?
4. What should "home" be: a pose you set by hand and save?
5. MuJoCo viewer window: keep it, or dashboard only?
6. Anything missing from the mode list or the interface?

## 9. Later extensions (not now)

- Failure detector → gamepad handoff (hook exists: `Controller.handoff()`), once the detector's
  false-alarm rate is low.
- Teleop/policy as an external source, with the gamepad as override.
- Connect to the dnn15 GPU server (Isaac Sim etc.).
