# PreciseControl: project plan (v3)

_2026-12-18. Organized by module. Claude Code builds it from `docs/TASKS.md`, one task at a time;
the rules it follows are in `CLAUDE.md`. Edit anything; decisions still open are in section 8._

## 1. Goal

A second way to drive the SO-ARM101, beside teleoperation: **precise, pendant-style jogging
with a game controller**, a **digital twin** that always shows the real arm, and **one interface**
that shows exactly what the twin shows and what you are controlling.

Teleop is for big, complex motions. PreciseControl is for small, exact ones: straight down
2 mm, one axis only, hold still while the gripper closes. Every run is logged for the
runtime-failure-detection research.

## 2. The three modules

```
                 ┌────────────────────────── CORE (shared) ──────────────────────────┐
                 │  model.py   MuJoCo model, joint names/limits, FK/IK                │
                 │  state.py   RobotState: the ONE snapshot everything reads          │
                 │  labels.py  the words on every screen (joints, pad buttons, modes) │
                 └───────────────┬─────────────────────┬─────────────────────────────┘
                                 │                     │
   ┌──────── 1. DIGITAL TWIN ────▼───┐   ┌──── 2. CONTROL ─▼───────────┐   ┌──── 3. INTERFACE ────┐
   │ servo bus (read)                │   │ gamepad input + mapping     │   │ dashboard (browser)  │
   │ connection lifecycle            │──►│ jog logic: modes, frames,   │   │  3D twin view        │
   │ calibration counts <-> radians  │   │   locks, speeds, teach pts  │   │  state, reasons      │
   │ twin loop: real -> model pose   │   │ arm bridge (the only writer)│   │  joints, tool point  │
   │ guided twin check + verify      │   │   deadman, caps, watchdog   │   │  controls (later)    │
   └─────────────────────────────────┘   └─────────────────────────────┘   │ viewer overlay       │
                 │                                   │                     └──────────▲───────────┘
                 └────────── writes RobotState ──────┴──── read only ────────────────┘
```

**One source of truth.** A single loop owns the arm and the model and publishes a `RobotState`
snapshot ~30 times a second. The MuJoCo viewer overlay and the web dashboard both draw **only
from that snapshot**, with the same model geometry, the same numbers and the same words
(`labels.py`). So the interface can never disagree with the twin: same pose, same joint angles,
same units, same mode names, same reason for "not moving".

### RobotState (the contract between the modules)

| Field | Meaning |
|---|---|
| `t`, `source` | time; `sim` / `real-readonly` / `real-armed` |
| `connection` | `DISCONNECTED / CONNECTED / LOST / ARMED`, plus a one-line reason |
| `calibration` | where the twin calibration came from (file, date) |
| `q_measured` | real joint angles (rad), from the twin; `None` if not connected |
| `q_target` | where control wants the joints (rad) |
| `q_goal` | what was actually sent to the servos (rad), after the safety caps |
| `counts` | raw servo counts (for the twin check) |
| `tcp_measured`, `tcp_target` | tool point (m, rad pitch) |
| `control` | mode, frame, axis lock, speed, selected joint, deadman, position lock, E-STOP, go-to, at-limit |
| `why_idle` | the single reason it isn't moving right now, or empty |
| `pad` | connected, name, live inputs (R1 held? sticks) |
| `events` | last N events and faults |

## 3. Module 1: Digital twin (build first)

**Purpose:** the real arm's motor positions drive the MuJoCo model, live, joint by joint,
within 2°. Read-only.

| Part | Job |
|---|---|
| servo bus (read) | read the 6 STS3215 positions; port auto-detect; ping; torque state; never raises on unplug |
| connection | `DISCONNECTED → CONNECTED → LOST → CONNECTED` with reasons; reconnect without restart; clean exit on Ctrl+C / window close / SIGTERM; Ctrl+Z refused |
| calibration | per joint `q = sign·(counts − zero)·2π/4096 + offset`; defaults from the LeRobot file; measured values saved to `~/.config/precisecontrol/twin_calibration.json` |
| twin loop | counts → calibration → model pose (kinematic), 60 Hz; publishes RobotState |
| twin check | guided by-hand procedure: direction of each joint, gripper closed/open, zero (L) pose, range report → saves the calibration |
| twin verify | 3 known positions per joint, pass = within 2°, dated report |

Only write allowed: torque OFF, after you confirm (so you can move the arm by hand).

**Done when:** every joint within 2° at 3 positions; moving one joint by hand moves only that
joint in the twin, the same way; unplug/replug recovers by itself.

## 4. Module 2: Control

**Purpose:** move the arm precisely with the gamepad, first the twin in sim, then the real arm.

| Part | Job |
|---|---|
| gamepad | read your pad (SDL mapping known for it; wizard as fallback, no duplicate bindings) |
| jog logic (pure) | pad → joint target. Modes and frames below. Speeds coarse / fine / ultra-fine / step |
| kinematics | tool point FK/IK on the same model the twin uses |
| arm bridge | the only code that writes to the servos: deadman, 60°/s cap, calibrated-range clip, 10° lead cap, tracking watchdog, torque limit, arm/disarm steps |
| run log | CSV per run: intent, goal, measured, mode, events |

Modes (pad names: R1 deadman, L1 speed, 1-4 face buttons, SELECT E-STOP, START):

| Mode | Moves | Inputs |
|---|---|---|
| JOINT | one selected joint | left stick ↕, D-pad ◀ ▶ selects |
| CARTESIAN · BASE | tool X / Y / Z, pitch held | left stick X/Y, right stick Z |
| CARTESIAN · TOOL | along the gripper / sideways / tool normal | same |
| CARTESIAN · CYLINDER | reach / swing / height (optional, decision 8.3) | same |
| wrist | pitch D-pad ▲ ▼, roll right stick ↔ | Cartesian |
| axis lock | free, one axis only, or a plane, in the current frame | button 4 |
| position lock | arm frozen, gripper still works | button 2 |
| teach points | save (START), go back in a straight line (R1 held) | pad + interface |

Safety rules (all modes): nothing moves without R1 (except bounded interface steps, decision
8.2); E-STOP on SELECT and in the interface, clearing re-syncs to the measured pose; lost pad
or lost arm → hold + E-STOP; torque limit; armed only after a typed/clicked confirmation;
exit keeps holding unless you choose release.

**Done when (sim):** every mode and lock works on the twin and the interface always says why
it isn't moving. **(real):** R1 + stick moves J2 smoothly, twin within 2°; releasing R1 stops at
once; Z-only lock 20 mm down with < 1 mm X/Y drift; step mode 10 × 1 mm = 10 ± 0.5 mm.

## 5. Module 3: Interface

**Purpose:** one screen that shows what the twin shows and what you are controlling, and later
lets you control from it.

| Part | Job |
|---|---|
| dashboard (browser) | 3D twin drawn from RobotState with the same model meshes; real (orange) and target (green) tool points |
| status | banner: connection + `why_idle` (e.g. "READ-ONLY: run armed to move", "Hold R1", "E-STOP"); mode, frame, speed, lock badges in the frame's own axis names |
| joints | bar per joint between its limits: measured, target, goal; selected joint highlighted; degrees with the same rounding as the overlay |
| twin panel | raw counts, calibration source, out-of-range warnings, twin check results |
| pad panel | live: which buttons are held, stick values, in your pad's names |
| events | connection changes, faults, E-STOP, teach points |
| controls (later) | connect / arm / disarm / disconnect, E-STOP button, mode/frame/speed/lock clicks, ±1 / ±0.1 mm steps, go-to XYZ, teach-point list |
| viewer overlay | the MuJoCo window shows the same lines as the dashboard banner (same `labels.py` text) |

**3D view: what am I controlling?** (mockup: https://claude.ai/artifact/DTqLo5z96t5k2fKwxXk159)

- Mode banner across the top in big type: JOINT / CARTESIAN BASE / TOOL / POSITION LOCK, with
  the selected joint or the active lock next to it, and `why_idle` in plain words.
- Joint mode: the selected joint's link glows in the accent colour, a curved arrow shows its
  rotation axis and + direction, the other links stay grey. The same colour marks its row in
  the joint list and its name on the pad panel.
- Cartesian modes: an axis gizmo at the tool point in the active frame (X red, Y green, Z blue).
  Locked axes turn grey with a lock; allowed axes stay bright; XY-plane lock draws the plane.
- A see-through ghost arm shows the target pose ahead of the measured arm.
- Position lock: the arm is drawn with a hold ring at the tool, and the banner says HOLD.
- Light, calm look; colour only means something (accent = selected, red = fault/E-STOP,
  green = connected/OK). Works in a 720 px pane.

**Rule:** the interface never computes its own state. If it needs a number, that number is
added to RobotState first.

**Done when:** for 10 random moments, every value on the dashboard equals the viewer overlay
and the RobotState log row of that moment; the 3D view matches the MuJoCo window pose.

## 6. Build order (milestones)

| # | Milestone | Modules | At the arm? |
|---|---|---|---|
| M1 | Digital twin, read-only (bus, connection, calibration, live twin, check, verify) | Core + 1 | yes (by hand, torque off) |
| M2 | Interface v1: read-only dashboard fed by the twin's RobotState (replaces today's) | 3 | yes (watch it) |
| M3 | Gamepad on your pad + jog logic on the twin in sim, with `why_idle` | 2 | no |
| M4 | Drive the real arm through the bridge (arm/disarm, torque limit, LOST → E-STOP) | 2 | yes |
| M5 | Interface v2: controls (buttons, steps, go-to, teach points) | 3 | yes |
| M6 | Research hooks: run log review, export, failure-handoff hook | 2 | - |

M2 comes right after the twin so that from then on you always look at the same thing the twin
computes, and every later feature appears there automatically.

## 7. What exists today and what happens to it

| Today (main) | Fate |
|---|---|
| sim, jog (joint + Cartesian BASE), kinematics, bridge, run log, gamepad + wizard | kept, refactored onto RobotState in M2/M3; wizard fixed in M3 |
| dashboard (read-only) | replaced in M2 by one fed by RobotState |
| branch `wip/modes-and-port` | frames, teach points, go-to, port detection, torque limit: reviewed and merged in M3/M4 |
| branch `wip/digital-twin` | first draft of M1 (calibration, connection, twin check): reference for the M1 tasks |

Known problems this plan fixes: wrong pad mapping (M3), mirror read-only not explained (M2
`why_idle`), Ctrl+Z froze the program with torque on (M1 connection), port errors (M1),
no force limit (M4), twin alignment never checked (M1), VS Code slow with the viewer
(M2: overlay at 30 Hz).

## 8. Decisions for you (only 0 is needed now)

0. Start M1 with Claude Code from `docs/TASKS.md`? (M1 needs none of the others.)
1. Default torque limit when armed: 50 %? (before M4)
2. Interface steps ≤ 5 mm without holding R1: allowed, or always R1? (before M5)
3. Keep the CYLINDER frame? (before M3)
4. Home pose: one you set by hand and save? (before M3)
5. Keep the MuJoCo window, or dashboard only once M2 works? (before M2)

## 9. Later extensions (not now)

- Failure detector → gamepad handoff (hook exists), once false alarms are rare.
- Teleop/policy as an external source with the gamepad as override.
- Connect to the dnn15 GPU server (Isaac Sim etc.).
