"""The real SO-ARM101: Feetech STS3215 bus, LeRobot calibration, and the safety layer.

Units: everything above this module is radians in the MuJoCo "new calibration" frame
(so101_new_calib.xml: zero = middle of each joint's range). This module converts to servo counts
with the LeRobot calibration file, the same way so101lab (convention A) does:

    arm joints:  q = sign * (counts - (range_min + range_max) / 2) * 2*pi / 4095
    gripper:     counts range_min..range_max  <->  model gripper range, linearly

Safety (ArmBridge):
  * the goal never moves faster than MAX_JOINT_SPEED per joint, whatever the jog asks for
  * goals are clipped to the calibrated range of each servo, minus a margin
  * the goal never leads the measured pose by more than MAX_LEAD (limits the push on a block)
  * a failed read holds the last goal; several in a row stop the run (TrackingFault)
  * tracking watchdog: if a joint lags its goal by more than TRACK_ERR for TRACK_TIME
    (blocked, collision, overload), the goal is set to where the arm really is, and
    the jog goes to E-STOP. That's a basic runtime failure monitor, logged for your research.
"""
import glob
import json
import os
import time

import numpy as np

from .config import JOINTS

CAL_PATH = os.path.expanduser(
    "~/.cache/huggingface/lerobot/calibration/robots/so_follower/khanh_follower.json")
COUNTS_PER_REV = 4095
IDS = [1, 2, 3, 4, 5, 6]
TORQUE_ENABLE, GOAL_POSITION, TORQUE_LIMIT, PRESENT_POSITION = 40, 42, 48, 56

MAX_JOINT_SPEED = np.deg2rad(60.0)   # rad/s cap on the goal, per joint (gripper included)
COUNT_MARGIN = 20                    # counts kept inside the calibrated range (~1.8 deg)
TRACK_ERR = np.deg2rad(8.0)          # lag that counts as "blocked"
TRACK_TIME = 0.3                     # s it must last
# the goal may lead the measured pose by at most this much, so a blocked joint can't build up
# a big push. The gripper gets more, so it can still squeeze an object.
MAX_LEAD = np.deg2rad([10, 10, 10, 10, 10, 30])
MAX_READ_FAILS = 20                  # consecutive failed reads before giving up (~0.2 s)


class TrackingFault(RuntimeError):
    pass


class Calibration:
    def __init__(self, cal, sim_lo, sim_hi, signs=None, zero="A"):
        """zero: "A" = middle of the calibrated range (LeRobot degrees mode, matches the
        new-calib model), "B" = 2047 for every joint. so101lab's FK check decides which."""
        self.cal = cal
        self.mn = np.array([cal[j]["range_min"] for j in JOINTS], float)
        self.mx = np.array([cal[j]["range_max"] for j in JOINTS], float)
        if zero == "A":
            self.mid = (self.mn + self.mx) / 2
        elif zero == "B":
            self.mid = np.full(6, 2047.0)
        else:
            raise ValueError(f"zero convention must be A or B, not {zero!r}")
        self.sign = np.ones(6) if signs is None else np.asarray(signs, float)
        self.g_lo, self.g_hi = float(sim_lo[5]), float(sim_hi[5])

    @classmethod
    def load(cls, path, sim_lo, sim_hi, signs=None, zero="A"):
        with open(path) as f:
            return cls(json.load(f), sim_lo, sim_hi, signs, zero)

    def to_rad(self, counts):
        c = np.asarray(counts, float)
        q = self.sign * (c - self.mid) * 2 * np.pi / COUNTS_PER_REV
        f = (c[5] - self.mn[5]) / (self.mx[5] - self.mn[5])
        q[5] = self.g_lo + f * (self.g_hi - self.g_lo)
        return q

    def to_counts(self, q):
        q = np.asarray(q, float)
        c = self.mid + self.sign * q * COUNTS_PER_REV / (2 * np.pi)
        f = (q[5] - self.g_lo) / (self.g_hi - self.g_lo)
        c[5] = self.mn[5] + f * (self.mx[5] - self.mn[5])
        return np.clip(c, self.mn + COUNT_MARGIN, self.mx - COUNT_MARGIN)


def find_port(port="auto"):
    """The serial port of the arm's servo board. "auto": the only USB serial port present."""
    if port and port != "auto":
        if os.path.exists(port):
            return port
        raise IOError(f"{port} does not exist. Ports present: {list_ports() or 'none'}. "
                      "Is the arm's USB cable in and the servo power on? Try --port auto.")
    ports = list_ports()
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise IOError("No USB serial port found (/dev/ttyACM*, /dev/ttyUSB*). Plug in the arm's "
                      "USB cable, check the servo board power, then run `ls /dev/ttyACM*` again.")
    raise IOError(f"Several serial ports: {ports}. Pick one with --port (unplug the arm, see "
                  "which one disappears: that's the arm; `lerobot-find-port` does the same).")


def list_ports():
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if by_id:
        return [os.path.realpath(p) for p in by_id]
    return sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))


class FeetechArm:
    """Minimal STS3215 access with scservo_sdk (installed with LeRobot)."""

    def __init__(self, port="auto", baud=1_000_000, allow_write=False):
        from scservo_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler
        self._ok = COMM_SUCCESS
        self.allow_write = allow_write
        port = find_port(port)
        self.port_name = port
        self.port, self.ph = PortHandler(port), PacketHandler(0)
        if not (self.port.openPort() and self.port.setBaudRate(baud)):
            raise IOError(f"cannot open {port} at {baud}. Is the arm plugged in and powered?")
        self.reader = GroupSyncRead(self.port, self.ph, PRESENT_POSITION, 2)
        for i in IDS:
            self.reader.addParam(i)

    def ping_all(self):
        """IDs that do not answer (empty list = all 6 present)."""
        missing = []
        for i in IDS:
            try:
                _, r, _ = self.ph.ping(self.port, i)
            except Exception:
                r = None
            if r != self._ok:
                missing.append(i)
        return missing

    def read_torque_enabled(self):
        """Torque_Enable of each servo (read-only), None where the read failed."""
        out = []
        for i in IDS:
            try:
                v, r, _ = self.ph.read1ByteTxRx(self.port, i, TORQUE_ENABLE)
            except Exception:
                r = None
            out.append(bool(v) if r == self._ok else None)
        return out

    def read_counts(self):
        try:
            r = self.reader.txRxPacket()
        except Exception:  # the USB device vanished (unplugged)
            return None
        if r != self._ok:
            return None
        if not all(self.reader.isAvailable(i, PRESENT_POSITION, 2) for i in IDS):
            return None
        return np.array([self.reader.getData(i, PRESENT_POSITION, 2) for i in IDS], float)

    def write_counts(self, counts):
        if not self.allow_write:
            raise PermissionError("arm opened read-only")
        from scservo_sdk import GroupSyncWrite
        w = GroupSyncWrite(self.port, self.ph, GOAL_POSITION, 2)
        for i, c in zip(IDS, counts):
            c = int(round(c))
            w.addParam(i, [c & 0xFF, (c >> 8) & 0xFF])
        return w.txPacket() == self._ok

    def set_torque_limit(self, fraction):
        """Max servo torque, as a fraction of the servo's maximum (RAM: resets on power cycle).
        Limits how hard the arm can push or squeeze."""
        if not self.allow_write:
            raise PermissionError("arm opened read-only")
        v = int(round(np.clip(fraction, 0.05, 1.0) * 1000))
        ok = True
        for i in IDS:
            for _ in range(3):
                self.ph.write2ByteTxRx(self.port, i, TORQUE_LIMIT, v)
                got, r, _ = self.ph.read2ByteTxRx(self.port, i, TORQUE_LIMIT)
                if r == self._ok and got == v:
                    break
            else:
                ok = False
        return ok

    def torque(self, on):
        if on and not self.allow_write:
            raise PermissionError("arm opened read-only")
        ok = True
        for i in IDS:
            for _ in range(3):
                self.ph.write1ByteTxRx(self.port, i, TORQUE_ENABLE, int(on))
                v, r, _ = self.ph.read1ByteTxRx(self.port, i, TORQUE_ENABLE)
                if r == self._ok and v == int(on):
                    break
            else:
                ok = False
        return ok

    def close(self):
        try:
            self.port.closePort()
        except Exception:
            pass


class ArmBridge:
    """Jog target (rad) -> safe servo goals, and measured counts -> rad.

    `arm` is anything with read_counts() / write_counts() / torque(); tests use a fake."""

    def __init__(self, arm, cal, armed=False, clock=time.monotonic, log=None, torque_limit=None):
        self.arm, self.cal, self.armed, self.clock = arm, cal, armed, clock
        self.torque_limit = torque_limit  # fraction 0..1 of max servo torque, None = leave as is
        self.goal = None       # rad, what was last sent
        self.q = None          # rad, last measurement
        self.fails = 0
        self.lag_since = None
        self.faults = []       # (t, kind, detail) for the dashboard and your logs
        self.log = log

    def read(self):
        c = self.arm.read_counts()
        if c is None:
            self.fails += 1
            if self.fails >= MAX_READ_FAILS:
                raise TrackingFault(f"{self.fails} failed reads in a row: check the USB cable and power")
            return self.q
        self.fails = 0
        self.q = self.cal.to_rad(c)
        return self.q

    def start(self):
        """Read the pose, and (armed) hold it with torque on. Returns the pose."""
        for _ in range(MAX_READ_FAILS):
            q = self.read()
            if q is not None:
                break
        else:
            raise TrackingFault("cannot read the arm")
        self.goal = q.copy()
        if self.armed:
            if self.torque_limit is not None and hasattr(self.arm, "set_torque_limit"):
                if not self.arm.set_torque_limit(self.torque_limit):
                    raise TrackingFault("torque limit was not confirmed by every servo")
            self.arm.write_counts(self.cal.to_counts(self.goal))
            if not self.arm.torque(True):
                raise TrackingFault("torque on was not confirmed by every servo")
        return q

    def command(self, target, dt):
        """Move the goal toward target at a capped speed and send it. Returns the sent goal.
        Returns None and records a fault if the watchdog trips."""
        if not self.armed:
            return None
        step = MAX_JOINT_SPEED * dt
        self.goal = self.goal + np.clip(np.asarray(target, float) - self.goal, -step, step)
        if self.q is not None:
            self.goal = np.clip(self.goal, self.q - MAX_LEAD, self.q + MAX_LEAD)
        # never command outside the calibrated range
        self.goal = self.cal.to_rad(self.cal.to_counts(self.goal))
        self.arm.write_counts(self.cal.to_counts(self.goal))
        if self.q is not None and self._watchdog():
            return None
        return self.goal

    def _watchdog(self):
        err = np.abs(self.goal - self.q)
        err[5] = 0  # the gripper is *meant* to stall on an object
        now = self.clock()
        if np.max(err) > TRACK_ERR:
            if self.lag_since is None:
                self.lag_since = now
            elif now - self.lag_since > TRACK_TIME:
                j = int(np.argmax(err))
                self.faults.append((now, "tracking", f"{JOINTS[j]} lagged {np.rad2deg(err[j]):.1f} deg"))
                if self.log:
                    self.log(f"FAULT tracking {JOINTS[j]} {np.rad2deg(err[j]):.1f} deg")
                self.hold()
                return True
        else:
            self.lag_since = None
        return False

    def hold(self):
        """Goal := measured pose (stop pushing)."""
        if self.q is not None:
            self.goal = self.q.copy()
            if self.armed:
                self.arm.write_counts(self.cal.to_counts(self.goal))
        self.lag_since = None

    def close(self, release=False):
        if self.armed:
            self.hold()
            if release:
                self.arm.torque(False)
        self.arm.close()
