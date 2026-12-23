"""Arm connection lifecycle: DISCONNECTED -> CONNECTED -> LOST -> CONNECTED, read-only.

One object owns the servo bus. It opens it read-only, pings the servos, reads positions, and
notices when the arm goes away (USB pulled, servo power off). Then it closes the bus and tries
again every second, so the program recovers by itself when the arm comes back.

Every state has a one-line reason for the human, and every state change goes to on_event.

The only write in here is torque_off(), and the caller must ask the human first (the arm drops).

Signals (install_signal_handlers): Ctrl+Z (SIGTSTP) is refused, because a suspended process
can't watch an arm; SIGTERM and SIGHUP raise KeyboardInterrupt so the normal cleanup runs.
"""
import os
import signal
import sys
import time

DISCONNECTED, CONNECTED, LOST = "DISCONNECTED", "CONNECTED", "LOST"
MAX_FAILS = 20          # failed reads in a row before LOST (~0.3 s at 60 Hz)
RETRY_S = 1.0           # reconnect attempt interval while LOST / DISCONNECTED
CONNECT_READS = 3       # reads tried during connect()


def _default_open(port):
    from .feetech import FeetechArm
    return FeetechArm(port, allow_write=False)


class ArmConnection:
    def __init__(self, port="auto", open_bus=_default_open, clock=time.monotonic,
                 on_event=None, port_present=os.path.exists, auto_retry=True):
        self.port = port
        self.open_bus = open_bus
        self.clock = clock
        self.on_event = on_event or (lambda state, reason: None)
        self.port_present = port_present
        self.auto_retry = auto_retry
        self.bus = None
        self.state = DISCONNECTED
        self.reason = "not connected yet"
        self.port_name = None
        self.missing = []
        self.torque = [None] * 6        # last known Torque_Enable per servo
        self.last_counts = None
        self.fails = 0
        self.last_try = None
        self.closed = False             # close() was called: no more retries

    # --- status ----------------------------------------------------------------------------
    @property
    def torque_on(self):
        return any(bool(t) for t in self.torque)

    def _set(self, state, reason):
        changed = state != self.state
        self.state, self.reason = state, reason
        if changed:
            self.on_event(state, reason)

    def _connected_reason(self):
        if self.torque_on:
            on = [i + 1 for i, t in enumerate(self.torque) if t]
            return (f"connected on {self.port_name}, torque ON (servos {on}): the arm holds "
                    "its pose and can't be moved by hand")
        return f"connected on {self.port_name}, torque OFF: you can move the arm by hand"

    # --- connect ---------------------------------------------------------------------------
    def connect(self):
        """Open the bus read-only and check the servos. Returns True when CONNECTED."""
        self.closed = False
        self.last_try = self.clock()
        why = self._try_open()
        if why is None:
            self.fails = 0
            self._set(CONNECTED, self._connected_reason())
            return True
        if self.state == LOST:
            self.reason = f"{self._lost_why()}; retrying every {RETRY_S:g} s"
        else:
            # report each failed first attempt, not only state changes, so the human sees why
            self.state, self.reason = DISCONNECTED, why
            self.on_event(DISCONNECTED, why)
        return False

    def _try_open(self):
        """None on success, else the reason it failed (and the bus is closed again)."""
        try:
            bus = self.open_bus(self.port)
        except (IOError, OSError) as e:
            return str(e)
        self.port_name = getattr(bus, "port_name", self.port)
        missing = bus.ping_all()
        if len(missing) == 6:
            _close(bus)
            return f"no servo answers on {self.port_name}: is the servo power on?"
        if missing:
            _close(bus)
            return (f"servos {missing} missing on {self.port_name}: check their cables "
                    "(or a servo ID mix-up)")
        counts = None
        for _ in range(CONNECT_READS):
            counts = bus.read_counts()
            if counts is not None:
                break
        if counts is None:
            _close(bus)
            return f"servos answer pings but position reads fail on {self.port_name}"
        self.bus, self.missing, self.last_counts = bus, missing, counts
        self.torque = list(bus.read_torque_enabled())
        return None

    def _lost_why(self):
        if self.port_name and not self.port_present(self.port_name):
            return "USB unplugged"
        return "no answer, power off?"

    # --- the loop calls this ---------------------------------------------------------------
    def read(self):
        """Present counts (6,), or None. Handles LOST and reconnecting by itself."""
        if self.state == CONNECTED:
            c = self.bus.read_counts()
            if c is not None:
                self.fails = 0
                self.last_counts = c
                return c
            self.fails += 1
            if self.fails >= MAX_FAILS:
                _close(self.bus)
                self.bus = None
                self.last_try = self.clock()
                self._set(LOST, f"{self._lost_why()}; retrying every {RETRY_S:g} s")
            return None
        if self.auto_retry and not self.closed:
            if self.last_try is None or self.clock() - self.last_try >= RETRY_S:
                if self.connect():
                    return self.last_counts
        return None

    # --- the only write ----------------------------------------------------------------------
    def torque_off(self):
        """Torque_Enable = 0 on all 6 servos, with read-back. ASK THE HUMAN FIRST: the arm drops.
        Returns True when every servo reads back torque off."""
        if self.state != CONNECTED:
            raise RuntimeError(f"torque off needs a connected arm (state: {self.state})")
        ok = bool(self.bus.torque(False))
        self.torque = list(self.bus.read_torque_enabled())
        ok = ok and not self.torque_on and all(t is not None for t in self.torque)
        self.reason = self._connected_reason()
        self.on_event(CONNECTED, ("torque OFF: " if ok else "torque off NOT confirmed: ")
                      + self.reason)
        return ok

    def close(self):
        """Disconnect for good (no retries). Never raises."""
        self.closed = True
        _close(self.bus)
        self.bus = None
        self._set(DISCONNECTED, "Disconnected.")


def _close(bus):
    if bus is None:
        return
    try:
        bus.close()
    except Exception:
        pass


# --- signals -------------------------------------------------------------------------------
def _refuse_suspend(signum, frame, stream=None):
    stream = stream or sys.stderr
    print("\nCtrl+Z refused: a suspended program can't watch the arm. "
          "Use Ctrl+C to quit cleanly.", file=stream, flush=True)


def _interrupt(signum, frame):
    raise KeyboardInterrupt(f"signal {signum}")


def install_signal_handlers():
    """Ctrl+Z refused; SIGTERM / SIGHUP -> KeyboardInterrupt. Main thread only.
    Returns the previous handlers ({signum: handler}) so callers/tests can restore them."""
    previous = {}
    for sig, handler in ((signal.SIGTSTP, _refuse_suspend), (signal.SIGTERM, _interrupt),
                         (signal.SIGHUP, _interrupt)):
        previous[sig] = signal.signal(sig, handler)
    return previous


def restore_signal_handlers(previous):
    for sig, handler in previous.items():
        signal.signal(sig, handler)
