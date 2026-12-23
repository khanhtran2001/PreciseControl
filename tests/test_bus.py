import unittest

import numpy as np

from precisecontrol.arm.feetech import find_port
from tests.fakes import FakeBus


class TestFindPort(unittest.TestCase):
    def test_given_path_exists(self):
        self.assertEqual(find_port("/dev/ttyACM3", list_ports=lambda: [], exists=lambda p: True),
                         "/dev/ttyACM3")

    def test_given_path_missing_lists_what_exists(self):
        with self.assertRaises(IOError) as e:
            find_port("/dev/ttyACM0", list_ports=lambda: ["/dev/ttyACM1"], exists=lambda p: False)
        self.assertIn("/dev/ttyACM0 does not exist", str(e.exception))
        self.assertIn("/dev/ttyACM1", str(e.exception))

    def test_auto_single(self):
        self.assertEqual(find_port("auto", list_ports=lambda: ["/dev/ttyACM1"]), "/dev/ttyACM1")
        self.assertEqual(find_port(None, list_ports=lambda: ["/dev/ttyUSB0"]), "/dev/ttyUSB0")

    def test_auto_none(self):
        with self.assertRaises(IOError) as e:
            find_port("auto", list_ports=lambda: [])
        self.assertIn("plug in", str(e.exception))
        self.assertIn("servo power", str(e.exception))

    def test_auto_several(self):
        with self.assertRaises(IOError) as e:
            find_port("auto", list_ports=lambda: ["/dev/ttyACM0", "/dev/ttyACM1"])
        msg = str(e.exception)
        self.assertIn("/dev/ttyACM0", msg)
        self.assertIn("/dev/ttyACM1", msg)
        self.assertIn("--port", msg)


class TestFakeBus(unittest.TestCase):
    """The fake behaves like the read-only FeetechArm helpers the M1 code relies on."""

    def test_normal(self):
        b = FakeBus()
        self.assertEqual(b.ping_all(), [])
        np.testing.assert_allclose(b.read_counts(), 2047)
        self.assertEqual(b.read_torque_enabled(), [False] * 6)

    def test_unplugged(self):
        b = FakeBus()
        b.unplugged = True
        self.assertIsNone(b.read_counts())
        self.assertEqual(b.ping_all(), [1, 2, 3, 4, 5, 6])
        with self.assertRaises(IOError):
            b.opener()()

    def test_power_off(self):
        b = FakeBus()
        b.power_off = True
        self.assertIs(b.opener()(), b)          # the port still opens
        self.assertEqual(b.ping_all(), [1, 2, 3, 4, 5, 6])
        self.assertIsNone(b.read_counts())

    def test_servo_3_missing(self):
        b = FakeBus()
        b.missing = {3}
        self.assertEqual(b.ping_all(), [3])
        self.assertIsNone(b.read_counts())
        self.assertIsNone(b.read_torque_enabled()[2])

    def test_close_never_raises(self):
        b = FakeBus()
        b.close()
        b.close()
        self.assertIsNone(b.read_counts())


if __name__ == "__main__":
    unittest.main()


class _Boom:
    def __getattr__(self, name):
        def f(*a, **k):
            raise OSError("device vanished")
        return f


class TestFeetechArmNeverRaises(unittest.TestCase):
    """A vanished USB device makes the SDK raise: the read helpers must return None instead."""

    def setUp(self):
        from precisecontrol.arm.feetech import FeetechArm
        a = object.__new__(FeetechArm)
        a._ok, a.allow_write = 0, False
        a.port = a.ph = a.reader = _Boom()
        self.arm = a

    def test_reads(self):
        self.assertIsNone(self.arm.read_counts())
        self.assertEqual(self.arm.ping_all(), [1, 2, 3, 4, 5, 6])
        self.assertEqual(self.arm.read_torque_enabled(), [None] * 6)
        self.arm.close()

    def test_read_only_refuses_writes(self):
        with self.assertRaises(PermissionError):
            self.arm.write_counts([2047] * 6)
        with self.assertRaises(PermissionError):
            self.arm.torque(True)
