# PreciseControl: learning plan

_2026-12-21. Companion to `docs/PLAN.md` (what we build) and `docs/TASKS.md` (the task prompts).
This file says **how you build it so that you understand every part**. Claude Code reads it
through `CLAUDE.md` and acts as a tutor, not as a code generator, for the parts marked "you write"._

## 1. Why this exists

Steps 1 to 4 were built fast. They work in sim, but most of the ideas inside them (how a servo
reports its angle, why the IK needs damping, why the bridge caps the "lead") were never yours.
If the arm does something odd, you can't tell whether it is the servo, the calibration, the model
or the jog logic. For a researcher in runtime failure detection, that is exactly the knowledge
that matters: **you can only detect a failure in a system you can explain when it works.**

So from now on every task has two outputs: working code, and something you now know and can
show you know.

## 2. The loop for every task: Predict, Build, Measure, Explain

| Step | You do | Claude Code does |
|---|---|---|
| 0. Read | Read the task's learning card (section 5) and its 1-2 sources | Points you to the exact pages, answers questions |
| 1. Predict | Before any code, answer the card's **Predict** questions in your notebook. Numbers, signs, sketches. Wrong is fine. | Asks the questions, waits, does not hint |
| 2. Build | Write the **you write** part yourself (the core idea, usually 10-60 lines) | Writes the plumbing (CLI, file I/O, viewer, test scaffolding). For your part: writes the tests first, then only reviews and gives hints when asked (3 levels: nudge, pointer, near-solution) |
| 3. Measure | Run the experiment (sim, fake bus or the arm read-only). Compare with your prediction. | Helps read the output, never "fixes" a surprise away before you wrote it down |
| 4. Break it | Do the card's **Break it** step: inject a fault on purpose, watch what the code does | Sets up the fake fault for you |
| 5. Explain | Answer the **Explain-back** questions without looking at the code | Checks the answers, says what is missing, asks one follow-up |

A task is **done** only when: tests pass, and your notebook entry has the prediction, the
result, the surprise (what you got wrong and why), and the explain-back answers.

### The notebook

`docs/notebook/<task>.md`, one file per task, in your words, committed with the task:

```markdown
# T1.1 Calibration
## Predict
## Result (numbers, plots, screenshots)
## Surprise: what I got wrong and why
## Decisions I made (and the reason)
## Explain-back answers
## Research note: what signal from this layer could reveal a failure?
```

The last heading ties every layer back to your research. By M4 you will have a list of
failure signals per layer that you understand from the inside.

### Three rules against "taking things for granted"

1. **No magic numbers.** Every constant gets a comment with where it came from:
   `datasheet`, `measured (notebook T1.5)`, or `chosen (reason)`. If nobody knows, it is a question
   for the notebook, not a constant.
2. **Two sources must agree.** Anything that crosses a boundary is checked by a second, independent
   route: the formula by hand vs the code, MuJoCo FK vs a ruler, the twin vs your eyes.
3. **Read before reuse.** Code from `so101lab`, LeRobot or the old branches is read and explained in the
   notebook before one line of it is used.

## 3. What you will know at the end (knowledge map)

Bottom layer first, which is also the build order.

| Layer | Concepts | Where you learn it |
|---|---|---|
| **A. Servo hardware** | magnetic encoder, 12-bit counts, the servo's own position loop (P/D/I registers), half-duplex TTL bus at 1 Mbaud, packets and checksums, memory table (Present_Position 56, Goal_Position 42, Torque_Enable 40, load, voltage, temperature), what "torque off" really means | M0.5, T1.2, T1.3 |
| **B. Mapping** | counts to radians, zero and sign conventions, why calibration files from two tools disagree, range clipping, verifying a mapping instead of trusting it | T1.1, T1.5, T1.6 |
| **C. Model** | MJCF body tree, joint axes and frames, `qpos`, sites, forward kinematics, what a kinematic (no physics) twin is vs a simulated one | M0.2, M0.3, T1.4 |
| **D. Motion maths** | Jacobian, singularities, condition number, damped least squares IK, why 4 joints for (x, y, z, pitch), frames (base / tool / cylinder) | M0.4, M3 |
| **E. Control software** | fixed-rate loops, threads, velocity jog as integration, rate limits, deadman, watchdogs, state machines (DISCONNECTED/CONNECTED/LOST/ARMED), signals (Ctrl+C, Ctrl+Z) | T1.3, T1.4, M3, M4 |
| **F. Safety engineering** | defence in depth, fail-safe defaults, one write path, lead cap vs torque limit, what each check catches and what it misses | M4 |
| **G. Interface** | single source of truth, why the UI never computes state, making "why is it not moving" explicit | M2, M5 |
| **H. Research** | run logs as data, labelled fault injection, false alarms vs misses | every "Break it" and "Research note", M6 |

## 4. New milestone M0: understand what already exists (before M1)

No new features. You read and probe today's code and model until you can explain it. Everything
runs in sim or read-only. Claude Code only answers questions and sets up scripts you ask for.

### M0.1 The map
- **Do:** from `__main__.py` and `today/controller.py` only, draw on paper the path of one stick push:
  pad read, jog update, target, bridge, servo goal, measurement, viewer. Name the function at each arrow.
- **Predict:** how many milliseconds between pushing the stick and the servo getting a new goal?
  (look for `CONTROL_HZ`).
- **Explain-back:** what is the difference between `target`, `goal` and `measured`? Why three?

### M0.2 The model
- **Read:** MuJoCo docs "Overview" + "XML reference: body, joint, site". Then the file
  `~/Projects/SO_ARM101_Simu/SO101/so101_new_calib.xml`.
- **Do:** write down the body tree (base to gripper), each joint's axis and range in degrees.
- **Predict:** if `shoulder_lift` goes +0.1 rad from zero, which way does the tool point move (x, y, z signs)?
- **Measure:** a 10-line script you write: set `qpos`, call `mj_kinematics`, print `site_xpos` of `gripperframe`.
- **Explain-back:** what is `jnt_qposadr` and why do we need it instead of using index i?

### M0.3 Forward kinematics by hand
- **Read:** Lynch & Park, *Modern Robotics* (free PDF), chapter 4.1 (product of exponentials) or any
  2-link planar arm derivation.
- **Do (you write):** `fk_by_hand(q)` for J2, J3, J4 in the arm's vertical plane, link lengths taken
  from the MJCF. Compare with `Kinematics.fk` at 20 random poses.
- **Predict:** how big will the difference be, and where does it come from?
- **Explain-back:** why does J1 (pan) not change the reach or height, and J5 (roll) not change the tool point?

### M0.4 Jacobian and IK
- **Read:** S. Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and
  Damped Least Squares* (2004), sections 1-5. Then `kinematics.py`.
- **Do:** print the 4x4 Jacobian and its condition number at the L pose, then while you stretch the
  arm out straight. Run the IK with `damping` = 0, 2e-3 and 0.1 toward a target near full reach.
- **Predict:** at which pose does the condition number explode? What does damping = 0 do there?
- **Break it:** ask for a target 5 cm beyond reach. What does the IK return? What would the arm do?
- **Explain-back:** in one sentence each: what does a column of J mean; what is a singularity physically
  on this arm; what does damping trade away?

### M0.5 Talk to one servo
- **Read:** the Feetech STS3215 memory table and the SCS/STS protocol description
  (packet: `FF FF ID LEN INSTR PARAMS CHECKSUM`).
- **Do (you write, read-only, you run it):** with `scservo_sdk` read Present_Position (address 56,
  2 bytes) of servo 1. Then compute by hand the checksum of that read packet and compare with
  what the SDK sends (print the bytes).
- **Predict:** the count value with the arm in the L pose. Then move J1 by hand 90 degrees: how many counts?
- **Explain-back:** why is the bus half-duplex and what does that mean for reading 6 servos at 60 Hz?
  What else could you read in the same packet that might predict a failure (load, temperature, voltage)?

**M0 is done** when your notebook has M0.1 to M0.5 and you can answer, without notes: "the arm
went to a pose 3 degrees off from the twin; list 4 places in the chain where that error could come from."

## 5. Learning cards for M1 (one per task in `TASKS.md`)

### T1.1 Calibration module
- **Learn:** layer B. Read the LeRobot calibration file of your arm and `today/calibration.py`.
- **Predict:** (1) The LeRobot file says `range_min`/`range_max` per joint. With convention A, what angle
  is `range_min` of `shoulder_lift`? (2) Today's code uses `COUNTS_PER_REV = 4095`, the task spec uses 4096.
  Which is right, and how many degrees of error does the wrong one make across a joint's full range?
  (3) Today's gripper is mapped linearly range-to-range; T1.1 maps it with the same 2pi/4096 rule plus an offset.
  Do they agree? When would they differ?
- **You write:** `to_rad`, `to_counts` and `from_lerobot`. Claude Code writes `load`/`save` and the tests first.
- **Break it:** a calibration file where one joint has `range_min > range_max`, and one where a joint is missing.
  What should happen? Decide, write it down, then make the code do it.
- **Explain-back:** why does the sign live in calibration and not in the model? Why clip in counts and not in radians?
- **Research note:** a wrong zero is a *silent* failure (everything works, offset by a constant). How could you detect it at runtime?

### T1.2 Servo bus: read-only access and port detection
- **Learn:** layer A. `/dev/serial/by-id` vs `/dev/ttyACM0`, udev, what happens to a file handle when USB vanishes.
- **Predict:** what exception does `scservo_sdk` raise (or not) when you pull the USB mid-read? Test it with the arm, read-only.
- **You write:** `find_port`. Claude Code writes the FakeBus.
- **Break it:** FakeBus "servo 3 missing". What does `read_counts` return, and is that the right design?
- **Explain-back:** why must `read_counts` never raise? Who decides what to do with a `None`?

### T1.3 Connection lifecycle
- **Learn:** layer E. Finite state machines; POSIX signals (SIGINT, SIGTERM, SIGTSTP); why Ctrl+Z with torque on is dangerous.
- **Predict:** draw the state diagram (states, events, arrows, reason text) before seeing any code.
- **You write:** the transition function (state + event -> new state + reason), as a pure function. Claude Code writes the class around it.
- **Break it:** unplug, replug, unplug again within 1 s. Does your diagram cover it?
- **Explain-back:** why 20 failed reads and not 1? What does that number cost in reaction time at 60 Hz?
- **Research note:** connection loss is your first labelled failure class. What would its log signature look like?

### T1.4 Live twin
- **Learn:** layers C + E. Kinematic twin (`mj_kinematics` only, no `mj_step`) vs a simulated twin; threads and why the viewer runs at 30 Hz while reading runs at 60 Hz.
- **Predict:** the latency between moving a joint by hand and the twin moving. Then measure it (filming the arm and screen at 60 fps works).
- **You write:** `TwinApp.step()` (read, convert, show). Claude Code writes the CLI, overlay and thread.
- **Break it:** make the reader slow (sleep 50 ms in the FakeBus). What happens to the loop rate and the overlay?
- **Explain-back:** why does the twin not use physics? When later would you want physics in the twin?

### T1.5 Guided twin check
- **Learn:** layer B. Why you verify a mapping with independent evidence (your eyes and hands), not with the same file it came from.
- **Predict:** before running it, write which joints you think have the wrong sign or a zero offset, from what you saw in T1.4.
- **You write:** the sign test (delta counts, threshold, "other joint moved" warning). Claude Code writes the guided dialogue.
- **Break it:** in the fake run, swap servo IDs 2 and 3. Does your check catch it? What message would help a future you?
- **Explain-back:** why 80 counts as the minimum move? Why median of 10 reads?

### T1.6 Twin verification
- **Learn:** layer B + measurement. Error budget: encoder resolution, backlash, calibration, model geometry.
- **Predict:** per joint, the error you expect at the 3 positions, and the biggest source.
- **You write:** the pass/fail rule and the report table.
- **Explain-back:** your error budget vs the measured errors. Which term did you over/under-estimate?
- **Research note:** the 2 degree threshold. Is it a good "failure" threshold at runtime too? Why or why not?

## 6. Learning goals for later milestones (cards written after M1)

| Milestone | Core questions you will be able to answer |
|---|---|
| M2 Interface v1 | Why one RobotState snapshot? What breaks if the dashboard computes its own angle? How does the browser get 30 Hz updates? |
| M3 Gamepad + jog | What is a deadzone and why is it a fraction of full scale? Jog = integrate a velocity: what happens to the target when `dt` jitters? How does axis lock work in a frame (project the velocity, then IK)? Why does step mode need edge detection? |
| M4 Real arm | What does each safety check catch, and what does it miss (write the table yourself)? Why lead cap *and* torque limit? Tune the servo P gain: what do you see? Tracking error as your first real failure signal. |
| M5 Interface v2 | Why the browser never writes to the servos directly. Bounded steps vs deadman. |
| M6 Research hooks | Turn every "Break it" into a labelled fault in the run log. Detector false alarms vs misses on your own data. |

## 7. Pace

One card per session is the right size: about 1-3 hours. Don't skip Predict to go faster: it is
the step that turns "it works" into "I knew it would work and why". If a card takes more than two
sessions, that is a sign the concept is new; tell Claude (the planner) and we split it.
