# PreciseControl: rules for coding agents

Precise jog control for a real **SO-ARM101** (LeRobot SO-101 follower, 6 Feetech STS3215 servos)
with a live MuJoCo twin. Design: `docs/PLAN.md`. Tasks: `docs/TASKS.md`. Learning: `docs/LEARNING.md`.

## The ten rules

**Control**
1. **Plan, then code.** Before editing, say in five lines or fewer: the goal, the files you will
   touch, and the check that proves it works. Wait for khanh's OK if it touches servo writes, units,
   a `docs/PLAN.md` decision or a new dependency. Stay in that scope; list other problems, don't fix them.
2. **Try on a trial branch, keep through a pull request.** Never push to `main`; khanh merges.
   - **Trial** (`trial/<idea>`): answers one question with a demo, in simulation only. Quick code is
     fine and rules 8 and 9 wait. It ends with a note in `docs/trials.md` on that branch: the
     question, how to run it, what we saw, keep or drop. Never merge a trial branch as it is.
   - **Keep**: once khanh says keep, rebuild the idea on a clean branch, one task per pull request,
     under all ten rules. Aim for under 300 changed lines of code (tests and docs not counted);
     past that, stop and split.

**Safety**
3. **Agents never power or move the arm.** Never run `--real armed`, write Goal_Position or change
   Torque_Enable (off makes the arm drop). Only khanh types those commands. Reading (`--real mirror`) is fine.
4. **One place writes to the servos** (`precisecontrol/robot.py`, moving to `precisecontrol/arm/`).
   Trials never change it. It must keep the speed cap,
   range clip, lead cap and tracking watchdog. The deadman is in the controller; the torque limit is
   not built yet. A change to any of these gets its own pull request, a fake-arm test for each
   behaviour, and a `/code-review` in fresh context.

**Quality**
5. **Show evidence, not "done".** Paste the command and the end of its output, with the skipped
   count. `OK (skipped=21)` means the MuJoCo model was missing and half the tests did not run.
6. **No magic numbers.** Each constant has a unit and a source: `datasheet`, `measured (notebook T1.5)`
   or `chosen (reason)`. If two files disagree on a number, stop and ask.
7. **Keep the layers apart.** Jog, modes, kinematics and calibration maths never import servo or
   screen code. The screen shows state and sends requests; it never computes its own numbers.

**Understanding**
8. **khanh writes the core idea.** For parts marked "you write" in `docs/LEARNING.md`: write the tests,
   ask the Predict questions, then review and hint only when asked. Those tests stay red until khanh
   makes them pass. If khanh says "just do it", do it and note what was skipped in `docs/notebook/`.
9. **Explain before merge.** End each pull request with: what changed, why this way, what could still
   go wrong, and one question for khanh to answer without looking at the code.

**Growth**
10. **Add a rule only after the same mistake happens twice**, with its reason. Remove a rule that no
    longer prevents a mistake. Keep this file under 80 lines; put long procedures in `docs/`.

## Conventions

- Radians and metres in code; degrees and mm only on screens and in docs.
- Joint order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.

## Commands

```bash
bash setup_env.sh && source .venv/bin/activate   # once; Python 3.12
python -m unittest discover -s tests -t .        # all tests, no hardware; want 0 skipped
python -m unittest tests.test_jog_joint          # one file
python -m precisecontrol --demo                  # sim with scripted input
```

## Facts you can't see from the code

- MuJoCo model, not in the repo: `~/Projects/SO_ARM101_Simu/SO101/scene.xml` (`so101_new_calib.xml`;
  zero pose = "L": upper arm up, forearm forward). Override with `PRECISE_MODEL` or `--model`.
- Calibration of this arm: `~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json`.
- Arm port: `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A018622-if00` (often `/dev/ttyACM0`).
- Gamepad: PS2-style "USB Gamepad" 0810:0001; L2/R2 are on/off; ANALOG must be on for the sticks.
- Read for ideas, never modify: `~/Projects/SO_101_Control/so101lab`.
- Never suspend (Ctrl+Z) a process while torque is on: the control loop and its watchdog stop.
