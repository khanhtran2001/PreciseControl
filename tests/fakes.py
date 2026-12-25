"""Fake servo bus for tests: no hardware. Shared by the M1 tests (bus, connection, twin)."""
import numpy as np

IDS = [1, 2, 3, 4, 5, 6]


class FakeBus:
    """Stands in for arm.feetech.FeetechArm.

    Switches:
      unplugged  USB gone: opening fails, reads fail, pings fail, the port path is gone
      power_off  port opens but no servo answers
      missing    set of servo IDs that don't answer (e.g. {3})
      fail_reads number of next read_counts() calls that fail (then it reads again)
    """

    def __init__(self, counts=None, port="/dev/ttyFAKE0"):
        self.counts = np.full(6, 2047.0) if counts is None else np.asarray(counts, float).copy()
        self.port_name = port
        self.unplugged = False
        self.power_off = False
        self.missing = set()
        self.fail_reads = 0
        self.torque_on = [False] * 6
        self.closed = False
        self.opens = 0
        self.writes = []          # (register, value) of every write, for "read-only" asserts
        self.reads = 0

    # --- what the code under test calls ----------------------------------------------------
    def _dead(self):
        return self.unplugged or self.power_off or self.closed

    def read_counts(self):
        self.reads += 1
        if self._dead() or self.missing:
            return None
        if self.fail_reads > 0:
            self.fail_reads -= 1
            return None
        return self.counts.copy()

    def ping_all(self):
        if self._dead():
            return list(IDS)
        return sorted(self.missing)

    def read_torque_enabled(self):
        if self._dead():
            return [None] * 6
        return [None if i in self.missing else self.torque_on[i - 1] for i in IDS]

    def torque(self, on):
        if on:
            raise AssertionError("tests must never switch torque ON")
        self.writes.append(("Torque_Enable", 0))
        if self._dead():
            return False
        for i in IDS:
            if i not in self.missing:
                self.torque_on[i - 1] = False
        return not self.missing

    def write_counts(self, counts):
        raise AssertionError("tests must never write Goal_Position through the read-only bus")

    def close(self):
        self.closed = True

    # --- test helpers ----------------------------------------------------------------------
    def opener(self):
        """open_bus(port) callable for ArmConnection: fails like the real one when unplugged."""
        def open_bus(port="auto"):
            if self.unplugged:
                raise IOError("No serial port found: plug in the arm's USB cable")
            self.closed = False
            self.opens += 1
            return self
        return open_bus

    def move(self, joint, dcounts):
        self.counts[joint] += dcounts
