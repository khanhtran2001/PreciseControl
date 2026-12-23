# Trial: what you see while driving the arm

Branch `trial/live-screen`, made from `trial/jog-screen`. Simulation only: this program never
opens the arm.

```bash
git fetch && git switch trial/live-screen
source .venv/bin/activate
python -m precisecontrol.trial_live      # then open http://localhost:8766
```

The gamepad is optional and works as in `jog-screen.md` (hold R1 to move).

## How to read the screen
- **Top bar:** mode, what you control, speed, lock, and the state of the arm with the reason.
- **Big view:** the solid arm is where the arm is. Blue is the joint you control, and the white
  arrow shows its + direction. In WORLD, the arrows at the tool are the free axes; locked ones are grey.
- **Green is the target:** a ghost arm in JOINT, a ring at the tool in WORLD.
- **Close-ups:** 40 mm around the tool on a 1 mm grid. They stay still while the tool moves, and
  re-centre when it gets near the edge.
- **Yellow line:** the path the tool really took. **White cross:** where you pressed Zero.
- **Numbers:** tool position from the base, and how far it moved since Zero.

## Try this
1. JOINT: select J3, press + a few times. Then "Pretend the arm is blocked" and press + again.
2. WORLD, lock Z ONLY, press Zero, press − on Z five times. Watch the side close-up.
3. Do 2 again in each layout: Arm only, Arm + close-ups, Everything.
4. In JOINT, change "Target shown as" while the arm is blocked.

## Decide
- Which layout do you drive with?
- Ghost arm, ring, or automatic?
- What did you never look at? It can go.

## What is a guess here
"Not following" means more than 5 mm or 2° off for 0.5 s. Those numbers were chosen for the
simulation; the real arm sags and lags more, so they need measuring. Freeing the simulated arm
makes it jump back to the target; on the real arm the bridge's lead cap has to prevent that.
