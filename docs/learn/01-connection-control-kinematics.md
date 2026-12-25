# 01. How the arm talks, how it is controlled, how it moves

_Answers to khanh's questions (2026-12-21): what does the arm send and receive, when and why,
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
 arm/feetech.py                            6 x STS3215 servo, IDs 1..6, daisy-chained
   │  scservo_sdk builds byte packets      each servo = small MCU + its own motor driver (H-bridge)
   ▼                                                    + DC motor + gearbox (~1:345)
 /dev/ttyACM0  (Linux serial device)                    + 12-bit magnetic encoder on the output
   │  USB                                  
   ▼                                       
 bus servo adapter (QinHeng CH343 chip) ─── one data wire (TTL, half-duplex, 1 Mbaud) ──► all 6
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

### 1.2 Inside one servo (and how deep you need to go)

**Servo** comes from *servomechanism* (Latin *servus*, servant): a motor that obeys a command
**and checks itself**. You give it a position; it keeps measuring (encoder) and correcting until it
is there. That is **closed-loop feedback**. A plain DC motor is open loop: power in, it spins, it
has no idea where it is. Each joint of the arm already runs its own closed loop; our software is a
second, slower loop on top.

Inside each STS3215 box: DC motor, gearbox, 12-bit magnetic encoder, and a small board with a
microcontroller **and its own motor driver**.

- **Motor driver:** the power stage between the chip (milliamps) and the motor (up to ~2 A): a set
  of transistor switches (MOSFETs) that connect the motor to the supply when the chip says so.
- **H-bridge:** those 4 switches arranged like the letter H around the motor.

```
   V+ ──┬─────────┬──
       S1        S3
        ├──(M)────┤
       S2        S4
  GND ──┴─────────┴──
```

  S1+S4 closed: forward. S3+S2: backward. S2+S4: motor wires shorted, **brake**. All open: motor
  disconnected, **coasts**. S1+S2 together would short the supply (shoot-through); the driver
  prevents it.
- **PWM:** the switches go fully on/off thousands of times a second; the on-fraction (duty cycle)
  sets the average voltage, so how hard the motor pushes.

How this shows up in the registers: the servo's PID outputs a direction + duty cycle for the
H-bridge. **Torque_Enable = 0** = all switches open, the arm can be moved by hand. **Torque_Limit**
caps the duty cycle. **Present_Load** is roughly that duty cycle (effort, not true force), and
**Present_Current** is the current through the bridge. Operating_Mode 2 (PWM) skips the PID and
lets you set the duty cycle yourself.

**How deep you need to go:** down to the numbers you read or write, plus one step below so you know
what they mean. Why that step matters: a high Present_Load on J2 might be a collision, but gravity
loads the shoulder all the time, low supply voltage needs more duty for the same force, and a hot
motor pushes less per unit of PWM. Same number, "collision" or "normal": telling them apart is the
false-alarm problem of failure detection. Skip transistor types, gate drivers, bridge design.

### 1.3 The chain is really one shared wire

Each servo has two identical 3-pin connectors (ground, power, data), wired straight through inside.
Servo 1 does **not** receive a packet and pass it on. Electrically all 6 sit on **one shared data
wire**, like 6 people on one phone line. How the right servo gets its message:

1. Every servo hears every packet at the same moment.
2. Each checks the checksum; a damaged packet is ignored.
3. Each checks the ID byte. Not its own: silent. Its own: it acts, and for a read it answers on
   the same wire.
4. ID 254 (`FE`) = everyone: all act, none answer.

Nothing routes or verifies along the chain; each servo filters for itself. Consequences:
- **Two servos with the same ID** answer at once and garble the reply (that is why LeRobot's motor
  setup connects one motor at a time when it assigns IDs).
- **Order on the cable does not matter**: servo 3 plugged first is still ID 3.
- **A loose cable in the middle** cuts data and power to every servo after it: "servos [4, 5, 6]
  missing" is a real failure mode.

Roles on the bus: the **PC is the master (host)**, it always speaks first; the **servos are slaves
(devices)**, they only answer when called. Newer documents say host/device or controller/target.

### 1.4 The adapter

The board between the PC and the arm is a **bus servo adapter** (also "serial bus servo driver
board", "URT board", "USB to TTL converter"). In SO-101 kits usually the **Waveshare Bus Servo
Adapter (A)** or Feetech's **FE-URT-1**. Your port name `usb-1a86_USB_Single_Serial` = USB vendor
1a86 (QinHeng/WCH), "USB Single Serial" = their CH343 USB-serial chip. Check the board's label or
`lsusb | grep 1a86`.

It does **not** change the message (the Feetech packet passes through unchanged). It adapts
**how the message travels**, like a travel plug adapter:
1. **USB to UART**: USB transfers on a differential pair in, plain UART bits at 1 Mbaud out (the CH343).
2. **Two wires to one**: the chip's separate TX and RX are merged onto the single servo data wire,
   with direction switching (talk, then listen).
3. **Voltage levels** of the data line.
4. **Power**: USB gives 5 V / ~0.5 A; six servos need your power brick (several amps). The board
   feeds that into the servo chain, separate from the PC.

It is **not** a motor driver: each servo has its own (section 1.2).

### 1.5 Protocol layers: PC to adapter, adapter to servos

| Layer | PC to adapter | Adapter to servos |
|---|---|---|
| Application (what it means) | (just carries the bytes) | **Feetech SCS/STS packets** |
| Data link | USB bulk transfers, class **CDC-ACM** | **UART 8N1, 1 Mbaud**, master/slave |
| Physical | USB 2.0 Full Speed (12 Mbit/s), differential pair | TTL logic level, **one half-duplex wire** |

**PC to adapter (USB):** the adapter is a **CDC-ACM** device, the standard "virtual serial port"
class, so Linux loads its generic `cdc_acm` driver and creates `/dev/ttyACM0` (hence "ACM").
The PC starts every USB transfer and polls in 1 ms frames: that is why one read round trip costs
~1-3 ms although the bytes take 0.6 ms on the servo wire. `scservo_sdk` opens the port through
`pyserial`; setting 1,000,000 baud is a USB control message that configures the chip's UART.

**Adapter to servos (UART):** low voltage = 0, high = 1. **8N1**: each byte = 1 start bit + 8 data
bits + no parity + 1 stop bit = 10 bits = 10 µs at 1 Mbaud. No clock wire: both sides agree on the
speed in advance ("asynchronous"). Not RS-485 (two-wire bus common on industrial robots).

**UART is not like HTTP**: they are different layers. HTTP says what messages mean (a request and
a reply). UART only says how bits travel on a wire. Here the **Feetech protocol plays the role of
HTTP** (request/reply: "read address 56 of servo 1" / "2048"), and UART is the signalling under it.
The Feetech protocol is nearly identical to **Dynamixel Protocol 1.0** (Robotis), whose manual is a
good second source.

**Serial, full- and half-duplex:** serial = the bits of a byte go one after another on one wire
(parallel = 8 wires side by side, old printer cables). A normal UART has two serial paths, TX and
RX, so both sides can send at once (**full-duplex**). The servo bus squeezes them into one wire
(**half-duplex**): the PC sends, stops and listens, then the servo answers. Hence the turn-taking.

### 1.6 Packets: the exact bytes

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


### 1.7 One packet, both hops (worked example)

**It is the same packet the whole way.** Think of a letter (Feetech packet) in an envelope (USB)
to a post office (adapter) that opens it and reads it aloud on the shared line (UART).

Read servo 1's position (address 56 = `0x38`, 2 bytes):
```
FF FF  01   04   02    38   02   BE
header ID   LEN  READ  addr  len  checksum = ~(01+04+02+38+02) = ~41 = BE
```
- **Hop 1, USB:** these 8 bytes are the payload of a USB bulk transfer. USB adds its own wrapping
  (sync, token, endpoint, CRC); Linux and the chip handle it, you never see it.
- **Hop 2, UART:** the adapter sends the same 8 bytes, each framed start + 8 bits + stop:
  80 bits = 80 µs.

Reply, if servo 1 is at 2048 counts:
```
FF FF  01   04   00     00 08   F2
header ID   LEN  ERROR  data    checksum
```
Little-endian, low byte first: `00 08` = 0x0800 = 2048. ERROR 00 = no fault.

Try it (read-only): `ph.read2ByteTxRx(port, 1, 56)` and print `txpacket` / `rxpacket` inside the
SDK's `protocol_packet_handler.py`.

### 1.8 Group packets: one packet for all 6?

**Writing goals: yes, one broadcast packet (SYNC_WRITE)** each tick:
```
FF FF  FE   16   83          2A    02      01 lo hi  02 lo hi  ...  06 lo hi   CHK
header all  LEN  SYNC_WRITE  addr  bytes   servo 1   servo 2        servo 6
                             (42)  each
```
The adapter does not split it: every servo hears the whole packet and takes the 3 bytes starting
with its own ID. Broadcast, so nobody replies.

- **One register block per packet:** one start address + length, the same for every servo. You
  can cover neighbouring registers (start 42, 6 bytes = Goal_Position + Goal_Time +
  Goal_Velocity). Registers far apart (Torque_Limit 48, Torque_Enable 40) need separate packets
  or one long block covering everything between.
- **Reading is 1 request, 6 replies (SYNC_READ):** "servos 1-6, 2 bytes from address 56"; then each
  servo answers with its own status packet, in the order of the list.
- **Not everything is grouped:** today's `torque()` writes Torque_Enable servo by servo and reads it
  back, because a broadcast gives no confirmation. For a safety setting, confirmation beats speed.

### 1.9 The memory table: what you can read and what you can control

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

#### What you can write, grouped by use

**Read-only:** Present_Position, Present_Velocity, Present_Load, Present_Voltage,
Present_Temperature, Status, Moving, Present_Current, model number, firmware version.

**SRAM: live commands** (fast, forgotten at power off; what a control program writes):

| Address | Field | When we write it |
|---|---|---|
| 42 | Goal_Position | every tick |
| 40 | Torque_Enable | arming (1), disarming (0) |
| 48 | Torque_Limit | once when arming (planned safety limit) |
| 41 / 44 / 46 | Acceleration / Goal_Time / Goal_Velocity | optional, shape the motion to the goal |
| 55 | Lock | 0 unlocks EEPROM for writing, 1 locks it again |

**EEPROM: configuration** (kept after power off; written once at setup, never in a loop because
EEPROM wears out; pattern: Lock = 0, write, Lock = 1):

| Address | Field | Who writes it |
|---|---|---|
| 5 / 6 | ID / Baud_Rate | LeRobot motor setup, once per motor. Dangerous: a wrong value makes the servo vanish from the bus |
| 9 / 11 | Min / Max_Position_Limit | LeRobot calibration |
| 31 | Homing_Offset | LeRobot calibration |
| 21 / 22 / 23 | P / D / I | LeRobot, at each connect |
| 7, 16, 33 | return delay, max torque, operating mode | LeRobot, at connect |

**In our project we write only SRAM, through the bridge** (Goal_Position, Torque_Enable,
Torque_Limit). EEPROM was set by LeRobot; we read it to check it matches the calibration file.
An M4 experiment may change P on purpose, with a notebook entry. Every write, even torque off, is
run by you (CLAUDE.md safety rules).

### 1.10 When: what one control tick looks like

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

### 1.11 Why: who decides what

| Decision | Made by | How often |
|---|---|---|
| where the tool should go | you, through the gamepad | when you move the stick |
| joint targets | our jog logic + IK | every tick (~100 Hz) |
| safe goal (speed cap, lead cap, range clip) | our bridge | every tick |
| motor voltage (PWM) to reach the goal | **the servo's own PID loop**, driving its H-bridge with PWM | much faster, inside the servo (kHz range, my estimate; not documented in what we have) |
| refuse goals out of range, cut torque on overheat/overload | the servo firmware | always |

### 1.12 Exercises (read-only, you run them)

1. Ping IDs 1-10: which answer? Unplug the cable between servo 3 and 4 and ping again. Predict first.
2. `udevadm info /dev/ttyACM0 | grep -i -E "driver|vendor|model"`: see the cdc_acm driver and the 1a86 chip.
3. Print the bytes the SDK sends and receives for one SYNC_READ (add a print in a copy of
   `txPacket`/`rxPacket`, or use `ph.read2ByteTxRx` on one servo). Compare with section 1.7.
4. Time 1000 sync reads in a loop. Mean and worst case? What loop rate does that allow?
5. Read Present_Load, Temperature and Voltage of all 6 while you hold the arm (torque off is not
   needed; reading is fine). Which change when you push on a joint?
6. Read Homing_Offset and Min/Max_Position_Limit and compare with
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

1. `today/calibration.py` uses `COUNTS_PER_REV = 4095`. LeRobot does the same (`max_res = resolution − 1`
   in `motors_bus.py`). The encoder has 4096 positions per turn. Which is physically right, and
   how many degrees apart are the two over a 180° joint range?
2. LeRobot writes `Homing_Offset` into the servo, so Present_Position is already shifted. Our
   "zero = (range_min + range_max)/2" then sits on top of that. Draw the chain: raw encoder →
   minus homing offset → minus mid-range → × 2π/4096 → + model offset. Where can an error hide?
3. Our write path sends Goal_Position by broadcast, with no reply. How would you know a goal was
   lost? (Hint: the next read, and what the watchdog compares.)
4. A failed read costs ~34 ms. With 20 failures before LOST, how long until we notice an
   unplugged cable? Is that acceptable while the arm is armed?

## Sources for Part 1
- Feetech STS manual / memory table (doc.feetech.cn), and LeRobot `motors/feetech/tables.py`.
- `scservo_sdk` source: `protocol_packet_handler.py` (packets, checksum), `port_handler.py` (timeouts).
- Robotis e-Manual, *Protocol 1.0* (clearest description of this packet style).
- SparkFun tutorial *Serial Communication* (UART, baud, 8N1).
- *USB in a NutShell* (beyondlogic.org), chapters 1-4 (background only).
- H-bridge and PWM: YouTube "H-bridge explained" (The Engineering Mindset, GreatScott!).
