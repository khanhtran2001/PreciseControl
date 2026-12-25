# Task list for Claude Code

How to use: Claude Code runs in `~/Projects/Precise_Control` and works through the task blocks
in order (or you paste one block at a time). It reads `CLAUDE.md` (rules) and `docs/PLAN.md`
(the why) by itself. A "You check" step needs your hands on the arm or pad: Claude Code stops
there, tells you what to do, and waits. It never moves the arm.

**Learning mode:** every task starts with its learning card in `docs/LEARNING.md` (Predict, you
write, Break it, Explain-back) and ends with a notebook entry in `docs/notebook/`. Do milestone
M0 (in `LEARNING.md`) before T1.1.

Every task follows the same rules: small diff, unit tests with a fake bus (no hardware),
all tests pass, notebook entry written, docs updated, one branch and one pull request that khanh merges (rules: `CLAUDE.md`).

Reference code: branch `wip/digital-twin` has a first draft of M1 (calib, connection, twin
check). Untested on hardware. Claude Code may read it for ideas but should build each task
fresh against the spec below.

---

## T0. Make the folder a git checkout (one-time)

```bash
cd ~/Projects/Precise_Control
git init && git remote add origin https://github.com/khanhtran2001/PreciseControl.git
git fetch && git reset --hard origin/main      # the folder already matches main
bash setup_env.sh && source .venv/bin/activate
python -m unittest discover -s tests -t .      # expect: OK
```

---

# Milestone 1: Digital twin (real arm → sim, read-only)

Goal: when any motor moves, the MuJoCo model moves the same way, joint by joint, within 2°.
Nothing in M1 writes to the servos except torque OFF after you confirm.

### T1.1 Calibration module

```text
Task T1.1 (Milestone 1, digital twin): create precisecontrol/arm/calib.py.

Spec:
- Class TwinCalibration holding, per joint (6, order from CLAUDE.md): zero (servo counts),
  sign (+1/-1), offset (rad), range_min/range_max (counts, from LeRobot).
- Rule for every joint, gripper included:
    q_model = sign * (counts - zero) * 2*pi/4096 + offset
  and the inverse to_counts(q), clipped to [range_min+20, range_max-20].
- from_lerobot(cal_dict, convention="A"): zero = (range_min+range_max)/2 for the arm joints
  ("A"), or 2047 ("B"); sign = +1; gripper: zero = range_min, offset = model gripper lower limit
  (-0.17453 rad, jaws closed).
- load(twin_path, lerobot_path): use ~/.config/precisecontrol/twin_calibration.json if it exists,
  else from_lerobot(LeRobot file). save(path, notes) writes JSON with the rule, date, notes, per-joint values.
- model_range(): calibrated count range expressed in model radians (lo, hi).
- Keep it pure (numpy + json only).

Tests (tests/test_calib.py): round trip to_rad(to_counts(q)) == q inside range; convention A
puts the range middle at 0 rad; sign -1 mirrors; gripper range_min maps to -0.17453; save/load
round trip in a temp dir; to_counts never leaves the calibrated range.
Do not touch arm/bridge.py yet. Commit "T1.1 calibration module".
```
You check: tests pass. Nothing to do at the arm.

### T1.2 Servo bus: read-only access and port detection

```text
Task T1.2: in precisecontrol/arm/feetech.py (FeetechArm) add read-only helpers and port detection.

Spec:
- find_port("auto"|path): if a path is given and exists, use it; "auto" = the only port in
  /dev/serial/by-id/* (resolved), else /dev/ttyACM*, /dev/ttyUSB*. Clear IOError messages for:
  no port ("plug in USB, check servo power"), several ports (list them, say "use --port"),
  given path missing (list what exists).
- FeetechArm(port="auto", allow_write=False) opens the port with find_port.
- ping_all() -> list of servo IDs (1..6) that do not answer.
- read_torque_enabled() -> [bool|None]*6 (register 40), read-only.
- read_counts() returns None (never raises) on a failed packet or a vanished USB device.
- close() never raises.

Tests: find_port messages with list_ports mocked; a FakeBus class in tests/fakes.py with
read_counts/ping_all/read_torque_enabled/close and switches to simulate "unplugged",
"power off" (pings fail), "servo 3 missing". Reuse it in later tasks.
Commit "T1.2 read-only bus helpers and port detection".
```
You check: `python -c "from precisecontrol.arm.feetech import find_port; print(find_port())"` prints your port.

### T1.3 Connection lifecycle (connect, lost, reconnect, clean exit)

```text
Task T1.3: create precisecontrol/arm/connection.py (see PLAN.md section 4.5).

Spec:
- ArmConnection(port="auto", open_bus=callable, clock=time.monotonic, on_event=callable).
- States DISCONNECTED, CONNECTED, LOST, each with a one-line human reason.
- connect(): open bus (read-only), ping all; reasons: no port / no servo answers ("servo power
  on?") / servos [ids] missing / reads fail. On success store torque state; the reason says
  whether torque is ON (then the arm can't be moved by hand).
- read(): returns counts or None. 20 failed reads in a row -> LOST ("USB unplugged" if no port
  exists any more, else "no answer, power off?"), close the bus, retry connect() every 1 s;
  when it answers again -> CONNECTED, no restart needed.
- torque_off(): the only write. Writes Torque_Enable=0 to all 6 with read-back. The caller must
  ask the human first.
- install_signal_handlers(): SIGTSTP (Ctrl+Z) prints a refusal and does NOT suspend;
  SIGTERM and SIGHUP raise KeyboardInterrupt so normal cleanup runs.
- Every state change is reported through on_event.

Tests with FakeBus + fake clock: connect ok; each failure reason; unplug mid-run -> LOST within
20 reads; replug -> CONNECTED after the retry interval; power-off case reason; torque_off only
when CONNECTED; SIGTSTP handler installed and doesn't stop the process (call the handler directly).
Commit "T1.3 arm connection lifecycle".
```
You check: nothing at the arm yet.

### T1.4 Live twin (read-only mirror)

```text
Task T1.4: create precisecontrol/twin.py with `python -m precisecontrol.twin`.

Spec:
- Loop at 60 Hz in a background thread: ArmConnection.read() -> TwinCalibration.to_rad ->
  SimTwin.show_pose(q) (kinematic, no physics) -> viewer overlay.
- Overlay (MuJoCo viewer set_texts): arm state + reason; per joint: counts, degrees, and
  "OUT OF MODEL RANGE" if outside the model joint limits; "(last seen)" while LOST;
  calibration source. Redraw at most 30 Hz.
- --headless prints the angles instead. --port, --model, --ignore-saved.
- --torque-off: when connected and torque is on, explain that the arm will drop, ask the human
  to hold it and type OFF; only then call torque_off().
- Uses install_signal_handlers(); Ctrl+C or closing the window disconnects cleanly
  ("Disconnected." printed).
- A TwinApp class with step() so tests can drive it without threads or a viewer.

Tests: TwinApp with FakeBus and viewer=False: counts change -> sim joint angles change by
sign*dcounts*2pi/4096; LOST keeps the last pose and marks it; reconnect resumes.
Commit "T1.4 live digital twin".
```
You check, at the arm (torque off, read-only):
`python -m precisecontrol.twin --torque-off` then move each joint by hand. Expected: the twin
follows. Note which joints go the wrong way or look offset. Unplug the USB for 3 s and plug it
back: "LOST" then live again, no restart. Press Ctrl+Z: refused. Ctrl+C: "Disconnected."

### T1.5 Guided twin check (ties the real arm to the sim)

```text
Task T1.5: add `python -m precisecontrol.twin check`: a terminal-guided procedure while the
twin keeps running in the viewer. Writes ~/.config/precisecontrol/twin_calibration.json.

Steps:
0. Wait for CONNECTED; if torque is on, offer the torque-off flow from T1.4.
1. Direction of each arm joint J1..J5. Start near the L pose (show the model zero pose in the
   viewer for 4 s). For each joint: "hold still, Enter" (median of 10 reads), then
   "move <instruction>, ~20-30 deg, Enter". Instructions chosen so the MODEL angle increases
   (derived from the model at the zero pose):
     J1 pan: turn the arm to ITS RIGHT (clockwise seen from above)
     J2 lift: lean the upper arm FORWARD
     J3 elbow: bend the elbow so the gripper goes DOWN
     J4 wrist flex: tilt the gripper tip DOWN
     J5 wrist roll: roll so the moving jaw goes LEFT (counter-clockwise seen from behind)
   sign = sign(delta counts). Reject if the joint moved < 80 counts; warn if another joint
   moved > 40 counts (and name it: could be a servo ID mix-up). Apply the sign live, then ask
   "does the twin move the same way? y/n" and record the answer.
2. Gripper: fully closed (Enter) -> zero = those counts; fully open (Enter) -> sign; report
   the opening angle.
3. Zero pose: show the model zero (L) pose; human puts the arm in it; read; print each
   joint's angle (should be ~0). If all within 4 deg, keep the LeRobot zeros; else offer to use
   the measured counts as zero for the joints that are off.
4. Report: calibrated range of each joint in model degrees vs the model limits (warn > 3 deg past).
5. Ask, then save, with notes (answers, L-pose errors). The live twin then uses it.
Keep the procedure logic testable: a function that takes a reader and an input function.

Tests: scripted inputs + FakeBus that "moves" joints: detects a reversed joint, detects the
wrong joint moved, gripper sign/zero, zero offsets kept vs replaced, saved file content.
Commit "T1.5 guided twin check".
```
You check, at the arm: run `python -m precisecontrol.twin check` and follow it. Keep the
printed report.

### T1.6 Milestone 1 acceptance

```text
Task T1.6: add `python -m precisecontrol.twin verify`: for each arm joint, ask the human to
put the joint at 3 positions they can measure (e.g. both mechanical ends, and the L pose), and
print measured twin angle vs the expected angle (ends: the model angle of the calibrated range
end; L pose: 0). Pass = within 2 deg. Also show the tool point (mm) from the model at the L pose
so it can be compared to a ruler on the table. Save a dated report under logs/twin_verify_*.md.
Update README with a "Digital twin" section (live, check, verify). Commit "T1.6 twin verification".
```
You check: every joint PASS (within 2°). **M1 is done when this passes.** Then tell Claude
(the planner) the report, and we plan M2 in detail.

---

# Later milestones (outline, detailed tasks written after M1 passes)

**M2. Interface v1** (read-only, fed by RobotState; design: PLAN.md section 5 and the mockup)
- T2.1 `state.py` RobotState + `labels.py` (one text source for overlay and dashboard).
- T2.2 Dashboard rebuilt from RobotState: mode banner with `why_idle`, connection chip, joint list.
- T2.3 3D view: SO-101 meshes, selected joint glow + rotation arrow, ghost target arm.
- T2.4 Cartesian gizmo at the tool: frame axes, locked axes greyed, lock plane drawn.
- T2.5 Pad panel (live inputs in your pad's names) and event log. Check: matches MuJoCo overlay.

**M3. Gamepad + jog the twin** (sim only)
- T3.1 SDL mapping for known pads; wizard only as fallback, no duplicate bindings, live test.
- T3.2 `why_idle` reasons (no pad, R1 not held, E-STOP, position lock, mirror read-only).
- T3.3 Review/merge frames, teach points, go-to from branch `wip/modes-and-port`.

**M4. Drive the real arm** (you at the arm for every test)
- T4.1 Bridge uses TwinCalibration; torque limit at arm time; arm/disarm/disconnect as steps.
- T4.2 LOST while armed: E-STOP; reconnect leaves it disarmed.
- T4.3 Real-arm acceptance (PLAN.md section 4), run by you.

**M5. Interface v2** (controls in the browser) · **M6. Research hooks** (see PLAN.md).
