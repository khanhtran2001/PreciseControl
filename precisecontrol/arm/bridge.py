"""The safety bridge: the only path from a target to the real motors.

Radians in, servo counts out. It works on any bus with read_counts / write_counts / torque, so the
tests use a fake one.

Safety (ArmBridge):
  * the goal never moves faster than MAX_JOINT_SPEED per joint, whatever the jog asks for
  * goals are clipped to the calibrated range of each servo, minus a margin
  * the goal never leads the measured pose by more than MAX_LEAD (limits the push on a block)
  * a failed read holds the last goal; several in a row stop the run (TrackingFault)
  * tracking watchdog: if a joint lags its goal by more than TRACK_ERR for TRACK_TIME
    (blocked, collision, overload), the goal is set to where the arm really is, and
    the jog goes to E-STOP. That's a basic runtime failure monitor, logged for your research.
"""
import time

import numpy as np

from ..config import JOINTS

MAX_JOINT_SPEED = np.deg2rad(60.0)   # rad/s cap on the goal, per joint (gripper included)
TRACK_ERR = np.deg2rad(8.0)          # lag that counts as "blocked"
TRACK_TIME = 0.3                     # s it must last
# the goal may lead the measured pose by at most this much, so a blocked joint can't build up
# a big push. The gripper gets more, so it can still squeeze an object.
MAX_LEAD = np.deg2rad([10, 10, 10, 10, 10, 30])
MAX_READ_FAILS = 20                  # consecutive failed reads before giving up (~0.2 s)


class TrackingFault(RuntimeError):
    pass


class ArmBridge:
    """Jog target (rad) -> safe servo goals, and measured counts -> rad.

    `arm` is anything with read_counts() / write_counts() / torque(); tests use a fake."""

    def __init__(self, arm, cal, armed=False, clock=time.monotonic, log=None):
        self.arm, self.cal, self.armed, self.clock = arm, cal, armed, clock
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
