# Design: modules and the interfaces between them

_2026-12-25, draft for khanh's review. `docs/PLAN.md` says **what** we build and in which order. This
file says **how the pieces fit**. The exact method names live in one place, the code:
`precisecontrol/contracts/ports.py`._

## 1. Goal

Build, test and understand **one module at a time**, with everything else replaced by a fake. When a
module is ready, plug it in without editing the others.

**Not a goal:** loading plugins at run time, several arms at once, or running modules on different
computers. Plain Python objects are enough for one arm and one operator.

## 2. The idea: follow one button press

You press **"Z −"** on the screen. The tool should go down 1 mm. The press is passed along like a
baton, and each module does one small thing with it:

```
 INPUT  ──►  CONTROL  ──►  MODE  ──►  SAFETY  ──►  ARM  ──►  SCREEN
```

| Step | Module | Its question | What it passes on |
|---|---|---|---|
| 1 | **Input** | What did you ask for? | "jog Z, −1 step" |
| 2 | **Control** | Is it allowed now? How far is one step? | "Z, −0.001 m" (or "no: E-STOP is on") |
| 3 | **Mode** (WORLD) | Which joint angles put the tool there? | J2 −0.02°, J3 +0.45°, J4 −0.43° |
| 4 | **Safety** | Is that move safe and slow enough? | the same angles, or a smaller move |
| 5 | **Arm** | - | moves, then reports its real angles |
| 6 | **Screen** (an Observer) | - | draws where the arm really is |

Two helpers are not in the line. **Kinematics** is the calculator the Mode uses in step 3. **App** is
the loop that carries the baton from one module to the next, many times a second.

### Now change one thing

Each module only cares about the baton it receives, not about who passed it. So you can swap one and
leave the rest alone:

| You want | You swap | Everything else |
|---|---|---|
| a keyboard instead of the screen | Input | stays the same |
| to move along the gripper, not the table | Mode: WORLD → TOOL | stays the same |
| the real arm instead of the simulation | Arm | stays the same |
| to test your own Mode with no arm at all | fakes for all the others | your Mode doesn't notice |

### Why "socket"?

A wall socket does not care whether you plug in a lamp or a phone charger. Only the shape of the plug
matters. Here the "shape" is a short list of functions a module must have. Every Arm, for example,
must have `read()` ("where are you?") and `send()` ("go here"). The simulated arm has both, so it
fits. The real arm will have both, so it will fit too.

The shapes are written in `precisecontrol/contracts/ports.py`.

## 3. The modules

The same modules in detail. Each row: its one job, what comes in and goes out, what it must not know,
who writes it.

| Module | One job | In → out | Must not know | Written by |
|---|---|---|---|---|
| **Input** `inputs/` | turn a device into Commands | device → list of Commands | modes' maths, the arm | Claude Code |
| **Control** `core/` | decide what is allowed; hold the choices and the target | Command → new target, or a reason | which device asked, which arm | Claude Code; khanh reviews the rules |
| **Mode** `modes/` | one way of moving | axis + small amount + target → new target, or a reason | speed, deadman, locks, devices | **khanh** |
| **Kinematics** `kinematics.py` | joint angles ↔ tool pose | angles ↔ x, y, z, pitch | everything else | exists; khanh studies it (M0) |
| **Safety** `arm/bridge.py` | the only way to the motors; enforce the limits | target → goal actually sent, or a fault | who asked, which mode | exists; khanh reviews |
| **Arm** `arm/`, `sim.py` | read and move six joints | goal → measured angles | everything above it | sim exists; real one in M5 |
| **Observer** `ui/`, `runlog.py`, twin | show or record | RobotState → pixels, a file | it asks nothing and changes nothing | Claude Code |
| **App** `app.py` | call the others in the right order | - | who is behind each socket | exists |

Two of the things passed along have names in the code. A **`Command`** is the request from step 1. A
**`RobotState`** is a snapshot of everything (angles, mode, why it isn't moving) that the App hands to
every Observer on each round. It is a copy, so a screen can't change it by accident.

Two details that matter:

- **The screen is two plugs.** Its buttons are an Input, its picture is an Observer. So it can never
  move the arm in a way the pad can't.
- **Counts and calibration stay inside the real Arm.** Everyone else speaks radians, so the simulation
  and the motors are interchangeable.

### Why a Mode is so small

Control has already checked the deadman, E-STOP and axis lock, and turned "stick half way at 10 %"
into "0.03 mm". A mode only answers: *from this target, 0.03 mm along X, what are the new joint
angles?* That is the part worth understanding, and it is testable in three lines.

`begin()` tells a mode that its starting point changed. Between those calls a Cartesian mode keeps its
own reference pose. I measured why, with today's inverse kinematics: over 100 steps of 1 mm along Z,
X slipped **0.4 mm** when the pose was recomputed from the joints each step, and **0.004 mm** when kept.

## 4. What happens when something breaks

| Breaks | What the app does |
|---|---|
| An input crashes | unplugs it, releases the deadman, E-STOP |
| A screen or log crashes | unplugs it; control goes on |
| The arm stops answering | sends nothing; when it is back, starts again from its real pose |
| Safety reports a fault | E-STOP, target set to where the arm is |

Each row has a test in `tests/test_app.py`.

## 5. Building one module alone

1. Branch from the base: `git switch dev && git pull && git switch -c module/world-mode`
2. In its test, check that it fits the socket, with fakes from `tests/fake_modules.py` around it:
   ```python
   check_mode(self, CartesianMode("WORLD", kin, frame), q0)   # tests/contract_checks.py
   ```
3. Add the module's own tests: is the maths right?
4. Pull request into `dev`. Only that module's files should change. If you need to edit another
   module, the socket is wrong: stop and change this document first.
5. Plugging it in is one line where the App is built.

**Example, the keyboard (later).** Write `inputs/keyboard.py` with `name`, `connected` and `poll()`,
run `check_input` on it, and add it to the App's list of inputs. No other file changes.

## 6. Branches

| Branch | Holds | Rule |
|---|---|---|
| `main` | what khanh accepted | only khanh merges |
| `dev` | the base: plan, rules, skeleton, sockets | module branches start here and come back by pull request |
| `module/<name>` | one module | short: a few days, then merge or drop |
| `trial/<idea>` | a quick demo to answer a question | never merged as it is |

The trials were built before these sockets. They still run on their own branches; what you keep from
them is rebuilt as modules.

## 7. How the rules are enforced

`tests/test_skeleton.py` fails if a module imports anything but `contracts/`, `config.py` and itself,
if a new file belongs to no module, or if anything outside `arm/` writes to the servos.

## 8. Alternatives considered

| Option | Why not |
|---|---|
| Modules call each other directly (today's `today/controller.py`) | quickest at first, but the pad, modes and arm are knotted together, so none can be tested or swapped alone |
| ROS 2 with ros2_control | the same idea done by a framework; you ruled ROS 2 out for now, and it is a lot to learn at once. These sockets map onto it later |
| Base classes to inherit from | works too, but ties every module to a shared parent. Python's `Protocol` only asks for the right methods |
| LeRobot's `Robot` class as our Arm | it adds cameras, recording and setup we don't need here. A small wrapper can offer it later for data collection |

**Where the idea comes from**
- [ros2_control](https://icube-robotics.github.io/ecat_ros2_workshop/tutorials/r2c_overview): controllers
  and hardware are separate plugins joined by a manager, so simulation and the real robot can be
  switched. Our Mode, Arm and App. Only one controller may claim a command at a time: our Control.
- [LeRobot, bring your own hardware](https://huggingface.co/docs/lerobot/integrate_hardware): one
  small contract per robot, with the motor bus and calibration inside it. `send_action` may return what
  was really sent after clipping, like our `q_goal`.
- [Ports and adapters](https://en.wikipedia.org/wiki/Hexagonal_architecture_(software)): several plugs
  can fit one socket, so a test script can stand in for a screen.

## 9. What is real today

| Socket | Plug that fits today | Still to do |
|---|---|---|
| App | `app.py`, tested with fakes and with the simulation | - |
| Kinematics, Arm (simulation) | `kinematics.py`, `sim.SimArm` | - |
| Input, Control, Mode | none (empty files) | M2 to M4 |
| Safety | none: `arm/bridge.py` has the limits but the old shape | give it the socket's shape, own pull request (M5) |
| Arm (real) | none: bus and calibration exist separately | combine them, read-only first (M5) |
| Observer | none: the page and log read today's program | M2 |

`python -m precisecontrol` still runs the old program in `today/` until these are filled.

## 10. Changes to PLAN.md v4, for you to confirm

1. **Axis lock is checked in Control, not in each mode.** One place says no, and modes get simpler.
2. **Modes receive an amount in m or rad**, not the raw command. They need not know about speeds.
3. **Safety sits above the simulation too**, so the simulation behaves like the real arm.

## 11. Decide

- **Are these the right eight modules?** If a row is unclear, that is a problem with the row.
- **Which module first?** I suggest JOINT mode: the smallest one, and it uses every socket once Control
  and one Input exist.
