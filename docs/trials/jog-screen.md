# Trial: jog from the screen and the pad

Branch `trial/jog-screen`. Simulation only: this program never opens the arm.

```bash
git fetch && git switch trial/jog-screen
source .venv/bin/activate
python -m precisecontrol.trial_jog      # then open http://localhost:8766
```

The gamepad is optional. With it: hold R1, left stick moves, 1 changes mode, L1 changes speed,
4 changes the axis lock, D-pad left/right picks the joint, SELECT is E-STOP.

## Try this
1. JOINT: press + on J3 a few times, then pick another joint with the D-pad while the stick is
   pushed. The new joint waits until the stick is back in the centre.
2. WORLD, Z ONLY: press − on Z. The tool point goes straight down and X, Y stay put.
3. WORLD, 100 %: press + on X until it is refused. The bottom line says why.
4. Press E-STOP, then try to move.

## Decide
- Do screen steps feel right without holding R1? (PLAN.md 11.2; at most 5 mm or 2° here)
- Are 8 speed levels useful, or too many?
- What do you look at while jogging: the arm view, the status line, or the numbers?

## What is new underneath
`commands.py` → `core/arbiter.py` (may it act?) → `core/control.py` → `modes/`. The pad and the
screen send the same commands. The maths in `modes/joint.py` and `modes/cartesian.py` is a stand-in
copied from today's code: yours to write in M3 and M4. The step sizes and speeds in
`core/state.py` are first guesses.

Not in this trial: TOOL, USER, CRANE, home, teach points, the run log, the real arm.
