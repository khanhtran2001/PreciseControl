"""The servo bus: Feetech STS3215 registers over USB. Reads by default; writes only if allowed.

Nothing but arm/bridge.py (goals, torque) and arm/connection.py (torque OFF, asked) may call the
write methods.
"""
import glob
import os

import numpy as np

IDS = [1, 2, 3, 4, 5, 6]
TORQUE_ENABLE, GOAL_POSITION, PRESENT_POSITION = 40, 42, 56


def list_ports():
    """Serial ports that could be the arm's servo board. /dev/serial/by-id/* (resolved) if any,
    else /dev/ttyACM* and /dev/ttyUSB*."""
    by_id = sorted(glob.glob("/dev/serial/by-id/*"))
    if by_id:
        return sorted({os.path.realpath(p) for p in by_id})
    return sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))


def find_port(port="auto", list_ports=list_ports, exists=os.path.exists):
    """The serial port of the arm's servo board.

    port: a path (used if it exists) or "auto" (the only serial port present). Raises IOError
    with a message that says what to do."""
    if port and port != "auto":
        if exists(port):
            return port
        present = list_ports()
        raise IOError(f"{port} does not exist. Ports present: {', '.join(present) or 'none'}. "
                      "Check the arm's USB cable, or use --port auto.")
    ports = list_ports()
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise IOError("No serial port found (/dev/serial/by-id, /dev/ttyACM*, /dev/ttyUSB*): "
                      "plug in the arm's USB cable and check the servo power.")
    raise IOError(f"Several serial ports: {', '.join(ports)}. Pick the arm's with --port "
                  "(unplug the arm and see which one disappears).")


class FeetechArm:
    """Minimal STS3215 access with scservo_sdk. Read-only unless allow_write.

    Read helpers never raise on a failed packet or a vanished USB device: they return None."""

    def __init__(self, port="auto", baud=1_000_000, allow_write=False):
        from scservo_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler
        self._ok = COMM_SUCCESS
        self.allow_write = allow_write
        self.port_name = find_port(port)
        self.port, self.ph = PortHandler(self.port_name), PacketHandler(0)
        try:
            opened = self.port.openPort() and self.port.setBaudRate(baud)
        except Exception as e:  # serial.SerialException, permission denied, ...
            raise IOError(f"cannot open {self.port_name}: {e}") from e
        if not opened:
            raise IOError(f"cannot open {self.port_name} at {baud} baud. Is the arm plugged in "
                          "and powered, and no other program (LeRobot) using it?")
        self.reader = GroupSyncRead(self.port, self.ph, PRESENT_POSITION, 2)
        for i in IDS:
            self.reader.addParam(i)

    def read_counts(self):
        """Present positions (6,) in counts, or None on any failure."""
        try:
            if self.reader.txRxPacket() != self._ok:
                return None
            if not all(self.reader.isAvailable(i, PRESENT_POSITION, 2) for i in IDS):
                return None
            return np.array([self.reader.getData(i, PRESENT_POSITION, 2) for i in IDS], float)
        except Exception:
            return None

    def ping_all(self):
        """IDs (of 1..6) that do not answer a ping."""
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
        """[True/False/None] * 6 from register 40 (None = no answer). Read-only."""
        out = []
        for i in IDS:
            try:
                v, r, _ = self.ph.read1ByteTxRx(self.port, i, TORQUE_ENABLE)
                out.append(bool(v) if r == self._ok else None)
            except Exception:
                out.append(None)
        return out

    def write_counts(self, counts):
        if not self.allow_write:
            raise PermissionError("arm opened read-only")
        from scservo_sdk import GroupSyncWrite
        w = GroupSyncWrite(self.port, self.ph, GOAL_POSITION, 2)
        for i, c in zip(IDS, counts):
            c = int(round(c))
            w.addParam(i, [c & 0xFF, (c >> 8) & 0xFF])
        return w.txPacket() == self._ok

    def torque(self, on):
        if on and not self.allow_write:
            raise PermissionError("arm opened read-only")
        ok = True
        for i in IDS:
            for _ in range(3):
                try:
                    self.ph.write1ByteTxRx(self.port, i, TORQUE_ENABLE, int(on))
                    v, r, _ = self.ph.read1ByteTxRx(self.port, i, TORQUE_ENABLE)
                except Exception:
                    continue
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
