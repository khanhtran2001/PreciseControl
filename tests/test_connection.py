import io
import signal
import unittest
from contextlib import redirect_stderr

from precisecontrol.arm import connection as cn
from precisecontrol.arm.connection import CONNECTED, DISCONNECTED, LOST, MAX_FAILS, RETRY_S, ArmConnection
from tests.fakes import FakeBus


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class TestArmConnection(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.clock = Clock()
        self.events = []
        self.conn = ArmConnection(open_bus=self.bus.opener(), clock=self.clock,
                                  on_event=lambda s, r: self.events.append((s, r)),
                                  port_present=lambda p: not self.bus.unplugged)

    def run_reads(self, n, dt=1 / 60):
        out = None
        for _ in range(n):
            self.clock.t += dt
            out = self.conn.read()
        return out

    def test_connect_ok_torque_off(self):
        self.assertTrue(self.conn.connect())
        self.assertEqual(self.conn.state, CONNECTED)
        self.assertIn("torque OFF", self.conn.reason)
        self.assertIn("by hand", self.conn.reason)
        self.assertEqual(self.events[-1][0], CONNECTED)
        self.assertIsNotNone(self.conn.read())
        self.assertEqual(self.bus.writes, [])          # connecting writes nothing

    def test_connect_reports_torque_on(self):
        self.bus.torque_on = [True] * 6
        self.conn.connect()
        self.assertTrue(self.conn.torque_on)
        self.assertIn("torque ON", self.conn.reason)
        self.assertIn("can't be moved by hand", self.conn.reason)

    def test_no_port(self):
        self.bus.unplugged = True
        self.assertFalse(self.conn.connect())
        self.assertEqual(self.conn.state, DISCONNECTED)
        self.assertIn("plug in", self.conn.reason)

    def test_no_servo_answers(self):
        self.bus.power_off = True
        self.assertFalse(self.conn.connect())
        self.assertIn("servo power on?", self.conn.reason)
        self.assertTrue(self.bus.closed)

    def test_servo_missing(self):
        self.bus.missing = {3}
        self.assertFalse(self.conn.connect())
        self.assertIn("servos [3] missing", self.conn.reason)

    def test_reads_fail(self):
        self.bus.fail_reads = 100
        self.assertFalse(self.conn.connect())
        self.assertIn("reads fail", self.conn.reason)

    def test_unplug_mid_run_goes_lost_then_recovers(self):
        self.conn.connect()
        self.run_reads(5)
        self.bus.unplugged = True
        for i in range(MAX_FAILS):
            self.assertEqual(self.conn.state, CONNECTED)
            self.assertIsNone(self.run_reads(1))
        self.assertEqual(self.conn.state, LOST)
        self.assertIn("USB unplugged", self.conn.reason)
        self.assertTrue(self.bus.closed)
        # still unplugged: stays LOST, and doesn't hammer the port
        opens = self.bus.opens
        self.run_reads(30)
        self.assertEqual(self.conn.state, LOST)
        self.assertLessEqual(self.bus.opens - opens, 1)
        # replug: back within one retry interval, no restart
        self.bus.unplugged = False
        self.run_reads(int(RETRY_S * 60) + 2)
        self.assertEqual(self.conn.state, CONNECTED)
        self.assertIsNotNone(self.conn.read())
        states = [s for s, _ in self.events]
        self.assertEqual(states, [CONNECTED, LOST, CONNECTED])

    def test_power_off_reason(self):
        self.conn.connect()
        self.bus.power_off = True
        self.run_reads(MAX_FAILS)
        self.assertEqual(self.conn.state, LOST)
        self.assertIn("power off?", self.conn.reason)
        self.run_reads(70)                       # retries, still no answer
        self.assertEqual(self.conn.state, LOST)
        self.bus.power_off = False
        self.run_reads(70)
        self.assertEqual(self.conn.state, CONNECTED)

    def test_disconnected_at_start_retries(self):
        self.bus.unplugged = True
        self.conn.connect()
        self.bus.unplugged = False
        self.run_reads(70)
        self.assertEqual(self.conn.state, CONNECTED)

    def test_torque_off_only_when_connected(self):
        with self.assertRaises(RuntimeError):
            self.conn.torque_off()
        self.assertEqual(self.bus.writes, [])
        self.bus.torque_on = [True] * 6
        self.conn.connect()
        self.assertTrue(self.conn.torque_off())
        self.assertFalse(self.conn.torque_on)
        self.assertEqual(self.bus.writes, [("Torque_Enable", 0)])
        self.assertIn("torque OFF", self.events[-1][1])

    def test_close(self):
        self.conn.connect()
        self.conn.close()
        self.assertEqual(self.conn.state, DISCONNECTED)
        self.assertEqual(self.conn.reason, "Disconnected.")
        self.assertTrue(self.bus.closed)
        self.run_reads(120)                      # no auto-reconnect after close()
        self.assertEqual(self.conn.state, DISCONNECTED)
        self.conn.close()                        # twice is fine


class TestSignals(unittest.TestCase):
    def test_handlers(self):
        prev = cn.install_signal_handlers()
        try:
            h = signal.getsignal(signal.SIGTSTP)
            err = io.StringIO()
            with redirect_stderr(err):
                h(signal.SIGTSTP, None)          # does not suspend, does not raise
            self.assertIn("Ctrl+Z refused", err.getvalue())
            for sig in (signal.SIGTERM, signal.SIGHUP):
                with self.assertRaises(KeyboardInterrupt):
                    signal.getsignal(sig)(sig, None)
        finally:
            cn.restore_signal_handlers(prev)
        self.assertIsNot(signal.getsignal(signal.SIGTSTP), cn._refuse_suspend)


if __name__ == "__main__":
    unittest.main()
