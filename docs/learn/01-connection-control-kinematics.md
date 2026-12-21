# 01. How the arm talks, how it is controlled, how it moves

_Answer to khanh's question (2026-12-21): what does the arm send and receive, when and why,
and what can be controlled by what; plus the basics of control and the kinematic model._

Facts about registers and packets were checked against the code you already have installed:
`scservo_sdk` (feetech-servo-sdk 1.0.0, files `protocol_packet_handler.py`, `port_handler.py`)
and LeRobot (`motors/feetech/tables.py`, `motors/motors_bus.py`, `robots/so101_follower`).
Where something is my estimate, it says so. Your job: verify the estimates on your arm.

---

## Part 1. The connection: what travels on the wire

### 1.1 The physical chain

```
 your PC (Python)                          the arm
 ───────────────                           ───────────────────────────────────────────
 robot.py                                  6 x STS3215 servo, IDs 1..6, daisy-chained
   │  scservo_sdk builds byte packets      each servo = small MCU + motor driver (H-bridge)
   ▼                                                    + DC motor + gearbox (~1:345)
 /dev/ttyACM0  (Linux serial device)                    + 12-bit magnetic encoder on the output
   │  USB                                  
   ▼                                       
 USB-serial board (QinHeng 1a86 chip) ─── one data wire (TTL, half-duplex, 1 Mbaud) ──► all 6
```

Three ideas to own:

1. **One wire, shared, half-duplex.** All 6 servos listen on the same wire. Only one device may
   talk at a time. The PC always speaks first; a servo only answers when addressed by its ID.
   That is why reading 6 servos takes turns, and why a servo with a wrong/duplicate ID corrupts
   the bus.
2. **1 Mbaud = 1,000,000 bits/s.** One byte on a UART is 10 bits (start + 8 data + stop), so
   **10 µs per byte**. The SDK computes exactly this: `tx_time_per_byte = 1000/baud * 10` ms.
3. **The servo is a computer.** It has its own memory (registers) and its own control loop. You
   never drive the motor directly. You write numbers into its memory; its own firmware does
   the rest.

### 1.2 Packets: the exact bytes

Every message from the PC (instruction packet):

```
FF FF | ID | LEN | INSTR | PARAM ... | CHECKSUM
```

- `FF FF` header. `ID` 1..6, or `FE` (254) = broadcast to all.
- `LEN` = number of params + 2.
- `INSTR`: 1 PING, 2 READ, 3 WRITE, 4 REG_WRITE, 5 ACTION, 0x82 SYNC_READ, 0x83 SYNC_WRITE.
- `CHECKSUM` = `~(ID + LEN + INSTR + params) & 0xFF` (sum of everything after the header,
  inverted, lowest byte). See `txPacket()` in `protocol_packet_handler.py`.

Every answer from a servo (status packet):

```
FF FF | ID | LEN | ERROR | DATA ... | CHECKSUM
```

`ERROR` is a bit field: the servo tells you about overload, overheating, voltage, angle limit
problems. **That byte is a free failure signal you are not reading yet.**

Multi-byte values are little-endian: count 2048 = `0x0800` is sent as `00 08`.

**Exercise (do it by hand, then check with Python):** the packet to READ 2 bytes from address 56
of servo 1 is `FF FF 01 04 02 38 02 CHK`. Compute CHK.

### 1.3 The memory table: what you can read and what you can control

Each servo's memory has two parts. **EEPROM** keeps values after power off (configuration;
limited write cycles, so never write it in a loop). **SRAM** is lost at power off (live commands
and live measurements). Selected rows. **EEPROM and SRAM rows are writable** (and readable); rows marked "read" are read-only measurements. We only write SRAM (Goal_Position, Torque_Enable, Torque_Limit); EEPROM was set by LeRobot and needs Lock (55) = 0 before a write:

| Address | Name | Memory | What it does / why you care |
|---|---|---|---|
| 5 | ID | EEPROM | the servo's address on the bus |
| 6 | Baud_Rate | EEPROM | must match the PC (1 Mbaud) |
| 7 | Return_Delay_Time | EEPROM | wait before answering; default 250 (= 500 µs), LeRobot sets 0 (2 µs) |
| 9 / 11 | Min / Max_Position_Limit | EEPROM | the servo refuses goals outside. LeRobot writes your calibrated range here |
| 16 | Max_Torque_Limit | EEPROM | torque ceiling at power-up |
| 21 / 22 / 23 | P / D / I_Coefficient | EEPROM | gains of the servo's own position loop. LeRobot sets P=16 (default 32, "to avoid shakiness"), I=0, D=32 |
| 31 | Homing_Offset | EEPROM | **Present_Position = actual_position − Homing_Offset.** LeRobot calibration writes it so the middle of your range reads ~2047 |
| 33 | Operating_Mode | EEPROM | 0 position, 1 velocity, 2 PWM, 3 step. We use 0 |
| 40 | **Torque_Enable** | SRAM | 1 = motor driven, 0 = motor free (arm drops, can be moved by hand) |
| 41 | Acceleration | SRAM | how fast the servo ramps its own speed (LeRobot: 254 = near max) |
| 42 | **Goal_Position** | SRAM | where you want it (counts). **This is the main control input** |
| 44 / 46 | Goal_Time / Goal_Velocity | SRAM | optional speed profile (0 = as fast as possible) |
| 48 | **Torque_Limit** | SRAM | live torque ceiling (0..1000 = 0..100 %). Our planned safety torque limit |
| 56 | **Present_Position** | read | encoder, 0..4095 counts per turn. **The main measurement** |
| 58 | Present_Velocity | read | measured speed |
| 60 | Present_Load | read | how hard the motor is working (sign = direction) |
| 62 / 63 | Present_Voltage / Temperature | read | supply and motor heat |
| 65 | Status | read | error flags (same idea as the ERROR byte) |
| 66 | Moving | read | 1 while it is still moving to the goal |
| 69 | Present_Current | read | motor current |

Source: `STS_SMS_SERIES_CONTROL_TABLE` in LeRobot `tables.py`, which points to Feetech's own
manual (doc.feetech.cn). Read the manual for units (load, current) before you use them as numbers.

**What controls what, in one sentence each:**
- Goal_Position decides **where**. Acceleration, Goal_Velocity and Goal_Time decide **how fast it
  gets there**. P/I/D decide **how stiff and how shaky** it is. Torque_Limit decides **how hard it
  may push**. Torque_Enable decides **whether it pushes at all**. Min/Max_Position_Limit decide
  **where it refuses to go**, even if our code is wrong.

### 1.4 When: what one control tick looks like

Our loop runs at 60-100 Hz, so one tick is 10-16 ms. In each tick:

1. **SYNC_READ** Present_Position of IDs 1..6 (one request, 6 answers in turn).
   Bytes on the wire: request 14 bytes, answers 6 × 8 = 48 bytes. 62 × 10 µs ≈ **0.6 ms**.
2. Compute: counts → radians → jog logic → new target → safety caps → goal counts.
3. **SYNC_WRITE** Goal_Position to all 6 in one broadcast packet (~26 bytes ≈ 0.3 ms).
   **Broadcast packets get no answer.** You never get a confirmation that a goal arrived; you
   only see it in the next reads.

The wire time is small. The real cost is USB: each request/answer round trip goes through USB
frames and the adapter, **my estimate 1-3 ms**. Measure it (exercise below).

**The dangerous case:** if a servo does not answer, the SDK waits for a timeout:
`(tx_time_per_byte × length) + LATENCY_TIMER × 2 + 2` ms with `LATENCY_TIMER = 16`, so
**about 34 ms per failed read**. One failed read already costs more than two ticks. That is why
the connection module counts failures and why a loose cable shows up as a stuttering loop
before it shows up as "LOST".

### 1.5 Why: who decides what

| Decision | Made by | How often |
|---|---|---|
| where the tool should go | you, through the gamepad | when you move the stick |
| joint targets | our jog logic + IK | every tick (~100 Hz) |
| safe goal (speed cap, lead cap, range clip) | our bridge | every tick |
| motor voltage (PWM) to reach the goal | **the servo's own PID loop** | much faster, inside the servo (kHz range, my estimate; not documented in what we have) |
| refuse goals out of range, cut torque on overheat/overload | the servo firmware | always |

### 1.6 Exercises (read-only, you run them)

1. Print the bytes the SDK sends and receives for one SYNC_READ (add a print in a copy of
   `txPacket`/`rxPacket`, or use `ph.read2ByteTxRx` on one servo). Check your hand checksum.
2. Time 1000 sync reads in a loop. Mean and worst case? What loop rate does that allow?
3. Read Present_Load, Temperature and Voltage of all 6 while you hold the arm (torque off is not
   needed; reading is fine). Which change when you push on a joint?
4. Read Homing_Offset and Min/Max_Position_Limit and compare with
   `khanh_follower.json`. Do they match? (They should: LeRobot wrote them.)

---

## Part 2. Control fundamentals

### 2.1 You control a position, not a force

The STS3215 in mode 0 is a **position servo**: you give a goal, its internal loop pushes until
the encoder says it is there. Our software is an outer loop that only moves the goal around.
This is a **cascade**:

```
 gamepad ──► jog (velocity → target) ──► bridge (caps) ──► Goal_Position ──► servo PID ──► motor
   ▲                                                                              │
   └──────────────── you see the arm / twin ◄── Present_Position ◄────────────────┘
```

Consequences you should be able to explain:
- **Jog = integrating a velocity.** The stick gives a speed; each tick the target moves by
  speed × dt. If dt jitters, the target jitters.
- **Tracking error** = goal − measured. In free motion it is small. When the arm hits something,
  the goal keeps going but the measurement stops: the error grows. That is the basic **contact /
  collision / failure signal**, and it is what our watchdog uses.
- **Why the lead cap matters:** a position servo pushes harder the further the goal is from
  where it is (P × error). If our goal runs 30° ahead of a blocked joint, the servo pushes at full
  force. Capping how far the goal may lead the measurement caps the push.
- **P gain:** higher = stiffer and more accurate, but more overshoot and shaking. LeRobot halves
  it (32 → 16) for that reason. Precision work may want something in between: an experiment for M4.

### 2.2 The PID idea in 4 lines

`u = P·e + I·∫e dt + D·de/dt`, with e = goal − position.
P pulls toward the goal, I removes the small steady error left by gravity, D damps the motion.
LeRobot sets I = 0, so expect a small steady error when gravity loads a joint (the shoulder most).
**Predict, then measure:** the steady error of J2 holding the arm horizontal.

### 2.3 Sources
- Brian Douglas, *Understanding PID Control* (MATLAB Tech Talks, YouTube, parts 1-3): the best
  short intuition.
- Åström & Murray, *Feedback Systems* (free online), ch. 1 and ch. 11 (PID).
- Lynch & Park, *Modern Robotics*, ch. 11.1-11.4 (robot motion control, free PDF + videos).

---

## Part 3. The kinematic model

### 3.1 Joint space vs task space
- **Joint space:** the 6 numbers q = (pan, lift, elbow, wrist flex, wrist roll, gripper) in rad.
  This is what the servos understand.
- **Task space:** where the tool is: x, y, z (m) and its orientation. This is what *you* care
  about when you say "2 mm down".
- **Forward kinematics (FK):** q → tool pose. Always one answer. MuJoCo does it with
  `mj_kinematics` from the body tree in the XML (each body = a rigid link placed relative to its
  parent, each joint = a rotation axis).
- **Inverse kinematics (IK):** tool pose → q. Zero, one or many answers. We solve it numerically.

### 3.2 Why our arm does (x, y, z, pitch) + roll
The SO-101 has 5 arm joints. A full tool pose needs 6 numbers (3 position + 3 rotation), so the arm
cannot reach every pose. Pan points the arm's vertical plane; lift, elbow and wrist flex place the
tool inside that plane and set its pitch; roll only spins the gripper. So 4 joints (J1-J4) for 4
numbers (x, y, z, pitch) and J5 separately. That is the design in `kinematics.py`.

### 3.3 The Jacobian: the bridge between joint speed and tool speed
`ẋ = J(q) · q̇`. Column k of J = how the tool moves when only joint k moves a little.
- To move the tool at velocity v, solve for q̇. Near a **singularity** (arm stretched straight, or
  the wrist right above the pan axis) J loses rank: some tool directions need near-infinite joint
  speed.
- **Damped least squares** `q̇ = Jᵀ (J Jᵀ + λ² I)⁻¹ v` trades a little accuracy for bounded joint
  speeds near singularities. λ is the `damping` in `kinematics.py`.

### 3.4 Sources (in order)
1. Lynch & Park, *Modern Robotics* (free PDF and Kevin Lynch's video lectures):
   ch. 2 (configuration space), ch. 3 (rigid-body motion, rotations), ch. 4 (FK), ch. 5 (Jacobian,
   singularities), ch. 6 (IK). Watch the videos at 1.25×, do 1-2 exercises per chapter.
2. S. Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped
   Least Squares methods* (2004), short and very clear.
3. MuJoCo documentation: *Overview* (model, data, body tree), *XML Reference* for `body`, `joint`,
   `site`, and the `mj_kinematics` / `mj_jac` functions.
4. Alternative textbook with Python code: Peter Corke, *Robotics, Vision and Control* (3rd ed.,
   Python), ch. 7-8.

---

## Things in our code worth questioning now

1. `robot.py` uses `COUNTS_PER_REV = 4095`. LeRobot does the same (`max_res = resolution − 1`
   in `motors_bus.py`). The encoder has 4096 positions per turn. Which is physically right, and
   how many degrees apart are the two over a 180° joint range?
2. LeRobot writes `Homing_Offset` into the servo, so Present_Position is already shifted. Our
   "zero = (range_min + range_max)/2" then sits on top of that. Draw the chain: raw encoder →
   minus homing offset → minus mid-range → × 2π/4096 → + model offset. Where can an error hide?
3. Our write path sends Goal_Position by broadcast, with no reply. How would you know a goal was
   lost? (Hint: the next read, and what the watchdog compares.)
4. A failed read costs ~34 ms. With 20 failures before LOST, how long until we notice an
   unplugged cable? Is that acceptable while the arm is armed?
