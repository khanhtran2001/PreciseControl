# PreciseControl: rules for Claude Code

Pendant-style precise jog control for a real **SO-ARM101** (LeRobot SO-101 follower, 6 Feetech
STS3215 servos) with a live MuJoCo twin. Plan: `docs/PLAN.md`. Task list: `docs/TASKS.md`.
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
