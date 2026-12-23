# PreciseControl: rules for Claude Code

Pendant-style precise jog control for a real **SO-ARM101** (LeRobot SO-101 follower, 6 Feetech
STS3215 servos) with a live MuJoCo twin. Plan: `docs/PLAN.md`. Task list: `docs/TASKS.md`.
Learning plan: `docs/LEARNING.md`.
Do one task at a time, in order, and stop for the human's check where a task says so.

## Environment

- Linux. Project venv: `bash setup_env.sh` once, then `source .venv/bin/activate`.
- Python 3.12, deps in `pyproject.toml` (numpy, mujoco, pygame, feetech-servo-sdk).
- MuJoCo model (do not copy into the repo): `~/Projects/SO_ARM101_Simu/SO101/scene.xml`
  (`so101_new_calib.xml`: zero pose = "L" pose, upper arm up, forearm forward). Override with
  `PRECISE_MODEL` or `--model`.
- LeRobot calibration of this arm: `~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json`.
- Arm port: `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A018622-if00` (usually `/dev/ttyACM0`).
- Gamepad: generic PS2-style "USB Gamepad" 0810:0001 (buttons 1-4, L1/L2/R1/R2, SELECT, START,
  ANALOG switch; L2/R2 are digital). SDL has a GameController mapping for it.
- Related code to reuse ideas from (read-only, don't modify): `~/Projects/SO_101_Control/so101lab`
  (bus.py, calib.py, kin.py, monitors.py).

## Commands

```bash
python -m unittest discover -s tests -t .      # all tests, no hardware, ~5 s
python -m precisecontrol --demo                # sim with scripted input
```

## Hard safety rules

1. **Never move the real arm on your own.** Don't run anything with `--real armed`, don't
   write Goal_Position or Torque_Enable=1, unless the human explicitly asks in this session.
2. Read-only access (`--real mirror`, the twin) is fine. Torque OFF is a write: only after
   the human confirms (the arm drops).
3. Every write path to the servos goes through one module (the bridge) with: deadman, speed
   cap, calibrated-range clip, lead cap, tracking watchdog, torque limit.
4. Never leave a process suspended (Ctrl+Z) while torque is on.
5. Hardware tests are run by the human. Code must have a fake-bus test for every behaviour
   before it touches the arm.

## Code conventions

- Units: radians and metres inside the code; degrees and mm only on screens and in docs.
- Joint order everywhere: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.
- Pure logic (jog, calibration maths) has no hardware or GUI imports, so it's unit-testable.
- Each task ends with: tests pass, README/docs updated, one commit with a clear message, push.
- Don't change `docs/PLAN.md` decisions without asking the human.

## Learning mode (tutor, not generator)

khanh builds this project to understand it. For every task, follow `docs/LEARNING.md`:

1. Start by showing the task's learning card. Ask its **Predict** questions and wait for his
   answers. Don't hint. He writes them in `docs/notebook/<task>.md`.
2. Never write the part the card marks **you write**. Write its unit tests first, then review his
   code. Point out bugs as questions ("what happens when counts < range_min?"). Give hints only
   when he asks, one level at a time: nudge, pointer, near-solution.
3. You write the plumbing (CLI, I/O, viewer, test scaffolding). After writing it, explain each
   non-obvious line in a few words, and say where each constant comes from.
4. Every constant gets a source comment: `datasheet`, `measured (notebook Tx.y)` or `chosen (reason)`.
5. Set up the card's **Break it** fault (fake bus or sim) and let him predict before running it.
6. Ask the **Explain-back** questions at the end; he answers without looking at the code. Say
   what is missing and ask one follow-up.
7. The task is done only when tests pass AND the notebook has: prediction, result, surprise,
   decisions, explain-back answers, research note. Commit the notebook with the task.
8. If he asks you to "just do it", do it, but write in the notebook what was skipped so it
   can be learned later.
