"""Connecting to the arm, losing it, and getting it back, with a reason for every state.

States:
    DISCONNECTED  not connected (yet)
    CONNECTED     port open, all 6 servos answer, positions are read (read-only)
    LOST          was connected, reads stopped (USB unplugged, servo power off). The program
                  keeps running and retries every second; when the arm answers again it is
                  CONNECTED again, without a restart.

Connecting never turns torque on and never writes a goal. The only write here is
torque_off(), which the caller must ask the person to confirm (the arm drops).

Also: process signals. Ctrl+Z (suspend) is refused, because a suspended program can't stop the
arm; SIGTERM / SIGHUP (terminal closed) become a normal Ctrl+C so cleanup runs.
"""
import signal
import time

from .robot import IDS, MAX_READ_FAILS, FeetechArm, list_ports

DISCONNECTED, CONNECTED, LOST = "DISCONNECTED", "CONNECTED", "LOST"
RETRY_S = 1.0


class ArmConnection:
    def __init__(self, port="auto", open_bus=None, clock=time.monotonic, on_event=print):
        self.port = port
        self.open_bus = open_bus or (lambda p: FeetechArm(p, allow_write=False))
        self.clock, self.on_event = clock, on_event
        self.bus = None
        self.state = DISCONNECTED
        self.reason = "not connected yet"
        self.fails = 0
        self.next_try = 0.0
        self.counts = None
        self.torque = None  # per-servo Torque_Enable at connect time

    @property
    def port_name(self):
        return getattr(self.bus, "port_name", self.port)

    def _set(self, state, reason):
        changed = (state, reason) != (self.state, self.reason)
        self.state, self.reason = state, reason
        if changed and self.on_event:
            self.on_event(f"{state}: {reason}")

    def connect(self):
        """One attempt. Returns True when CONNECTED; otherwise self.reason says why."""
        fail_state = LOST if self.state == LOST else DISCONNECTED
        try:
            bus = self.open_bus(self.port)
        except Exception as e:  # no port, permission, busy
            self._set(fail_state, str(e).split("\n")[0])
            return False
        missing = bus.ping_all() if hasattr(bus, "ping_all") else []
        if len(missing) == len(IDS):
            bus.close()
            self._set(fail_state, f"port {getattr(bus, 'port_name', '?')} open, but no servo answers: "
                                  "is the servo power supply on?")
            return False
        if missing:
            bus.close()
            self._set(fail_state, f"servo(s) {missing} do not answer: check their cables")
            return False
        c = bus.read_counts()
        if c is None:
            bus.close()
            self._set(fail_state, "servos answer pings but position reads fail")
            return False
        self.bus, self.counts, self.fails = bus, c, 0
        self.torque = bus.read_torque_enabled() if hasattr(bus, "read_torque_enabled") else None
        on = [IDS[i] for i, t in enumerate(self.torque or []) if t]
        extra = f"; torque is ON on servos {on}" if on else "; torque off (you can move it by hand)"
        self._set(CONNECTED, f"arm on {self.port_name}, 6/6 servos{extra}")
        return True

    def read(self):
        """Latest counts (6,), or None while not connected. Handles loss and reconnection."""
        now = self.clock()
        if self.state != CONNECTED:
            if now >= self.next_try:
                self.next_try = now + RETRY_S
                if self.connect():
                    return self.counts
            return None
        c = self.bus.read_counts()
        if c is None:
            self.fails += 1
            if self.fails >= MAX_READ_FAILS:
                self.bus.close()
                self.bus = None
                self.next_try = now + RETRY_S
                ports = list_ports()
                why = ("USB unplugged" if not ports else "no answer from the servos (power off?)")
                self._set(LOST, f"arm lost: {why}. Waiting for it to come back...")
            return None
        self.fails = 0
        self.counts = c
        return c

    def torque_off(self):
        """Explicit, confirmed by the caller: the arm goes limp and drops under gravity."""
        if self.state != CONNECTED:
            return False
        ok = _torque_off(self.bus)
        if hasattr(self.bus, "read_torque_enabled"):
            self.torque = self.bus.read_torque_enabled()
        return ok

    def close(self):
        if self.bus is not None:
            self.bus.close()
            self.bus = None
        self._set(DISCONNECTED, "closed")


def _torque_off(bus):
    """Torque off without needing a write-enabled bus (it only ever releases)."""
    if hasattr(bus, "ph"):
        ok = True
        for i in IDS:
            for _ in range(3):
                bus.ph.write1ByteTxRx(bus.port, i, 40, 0)
                v, r, _ = bus.ph.read1ByteTxRx(bus.port, i, 40)
                if r == bus._ok and v == 0:
                    break
            else:
                ok = False
        return ok
    return bus.torque(False)


def install_signal_handlers():
    """Ctrl+Z refused; SIGTERM / SIGHUP -> KeyboardInterrupt so the normal cleanup runs."""
    def refuse(*_):
        print("\n[Ctrl+Z ignored] Suspending would freeze the arm control. Use Ctrl+C to quit.",
              flush=True)

    def stop(*_):
        raise KeyboardInterrupt

    for sig, h in ((getattr(signal, "SIGTSTP", None), refuse), (signal.SIGTERM, stop),
                   (getattr(signal, "SIGHUP", None), stop)):
        if sig is not None:
            try:
                signal.signal(sig, h)
            except (ValueError, OSError):  # not the main thread / not supported
                pass
