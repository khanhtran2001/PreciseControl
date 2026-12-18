# PreciseControl: project plan

_Draft for review, 2026-12-18. Nothing below is built until you agree. Edit freely._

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
| G7 | VS Code "not responding" while the viewer runs | likely the viewer redrawing every 10 ms plus a terminal flooded/stopped | redraw the viewer at 30 Hz, measure CPU |
| G8 | Twin vs real alignment unchecked | zero convention A/B and joint signs never confirmed on this arm | mirror check procedure (M1) with a pass/fail table |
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
  (Decide in section 7.)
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

## 5. Milestones and acceptance tests

Each milestone ends with a push to `main` and a check you run on the real arm.

**M0. Make what exists usable (first)**
- Wizard: no duplicate bindings, confirm each, live test at the end. Offer SDL mapping when known.
- Clear on-screen reasons: MIRROR read-only, no pad, R1 not held, E-STOP. Live pad row. PS labels.
- Port auto-detect, torque limit option, viewer at 30 Hz.
- *Accept:* with the arm armed, holding R1 and pushing the left stick moves J2 smoothly in the
  real arm and the twin; releasing R1 stops it at once; SELECT stops it; you can tell from the
  screen why it isn't moving in each of the 4 "not moving" cases.

**M1. Trust the twin**
- Mirror check procedure: move each joint by hand to 3 marked positions, compare twin vs real.
- Confirm zero convention (A/B) and joint signs; pick a safe ready/home pose.
- *Accept:* every joint within 2° of the marked positions; tool point error documented.

**M2. Control modes**
- TOOL and CYLINDER frames, teach points, go-to (from the WIP branch, reviewed).
- *Accept:* on the real arm, Z-only lock moves 20 mm down with < 1 mm drift in X/Y (measured
  with a ruler or dial); step mode 10 × 1 mm = 10 ± 0.5 mm; a teach point returns within 1 mm.

**M3. Control-panel dashboard**
- Clickable mode/frame/speed/lock, step buttons, go-to XYZ, teach points, E-STOP button.
- *Accept:* a full pick-and-place approach done from the dashboard + R1 only.

**M4. Research hooks**
- Run log reviewed with you against what the failure detector needs; export to your
  so101lab episode format if useful.

## 6. Order and rough effort

M0 → M1 → M2 → M3 → M4. M0 and M1 need you at the arm (I can't press buttons or move the
arm by hand); I prepare everything so each check is one command.

## 7. Decisions needed from you

1. Default torque limit when armed: 50 %? (lower = safer, but may sag under gravity)
2. Dashboard steps without R1 (≤ 5 mm, at fine speed): allowed, or always require R1?
3. Keep the CYLINDER frame?
4. What should "home" be: a pose you set by hand and save?
5. MuJoCo viewer window: keep it, or dashboard only?
6. Anything missing from the mode list or the interface?

## 8. Later extensions (not now)

- Failure detector → gamepad handoff (hook exists: `Controller.handoff()`), once the detector's
  false-alarm rate is low.
- Teleop/policy as an external source, with the gamepad as override.
- Connect to the dnn15 GPU server (Isaac Sim etc.).
