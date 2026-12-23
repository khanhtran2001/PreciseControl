# Trial: the calibration screen

Branch `trial/calibration-screen`. Simulated arm only: this program never opens the real arm and
saves nothing. Sliders stand in for your hands.

```bash
git fetch && git switch trial/calibration-screen
source .venv/bin/activate
python -m precisecontrol.trial_calib    # then open http://localhost:8766
```

See-through blue is where the arm really is. Yellow is what the program believes from the motor
counts. They match only when the calibration is right.

## Try this
1. "One motor reversed": move the J3 slider before pressing Start. The two arms split. Then do the
   five steps and watch them join at step 3.
2. "Motors 2 and 3 swapped": the check stops at step 2 and names the wrong motor.
3. In any step, move a joint you were not asked to move. Its row turns red.

## Decide
- Is one big instruction plus the motor table enough, or too much, when you stand at the arm?
- Is the text big enough to read from where you hold the arm?
- Should Start / Check also be on the gamepad, so you don't need the mouse?

## What is new underneath
`arm/direction_check.py` holds the rule (`judge`). It is a stand-in: yours to write in T1.5. The
thresholds (80 and 40 counts) come from the T1.5 task. The real arm would replace `FakeArm` by
reading counts through `arm/connection.py`, which is read-only.

Not in this trial: the gripper, the zero (L) pose, the range report, saving, the real arm.
