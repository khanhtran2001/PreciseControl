import io
import unittest

import numpy as np

from precisecontrol.arm.calib import RAD_PER_COUNT
from precisecontrol.arm.connection import CONNECTED, LOST, MAX_FAILS, RETRY_S, ArmConnection
from precisecontrol.twin import TwinApp, torque_off_flow
from tests.fakes import FakeBus
from tests.helpers import needs_model
from tests.test_calib import LEROBOT
from tests.test_connection import Clock


def make_app(bus, cal=None):
    from precisecontrol.arm.calib import TwinCalibration
    from precisecontrol.sim import SimTwin
    clock = Clock()
    cal = cal or TwinCalibration.from_lerobot(LEROBOT)
    conn = ArmConnection(open_bus=bus.opener(), clock=clock,
                         port_present=lambda p: not bus.unplugged)
    app = TwinApp(conn, cal, SimTwin(), viewer=False, clock=clock)
    return app, clock


@needs_model
class TestTwinApp(unittest.TestCase):
    def setUp(self):
        from precisecontrol.arm.calib import TwinCalibration
        self.cal = TwinCalibration.from_lerobot(LEROBOT)
        self.bus = FakeBus(counts=self.cal.zero.copy())  # middle of every range (L pose)
        self.app, self.clock = make_app(self.bus, self.cal)
        self.app.conn.connect()

    def tick(self, n=1):
        for _ in range(n):
            self.clock.t += 1 / 60
            self.app.step()

    def test_counts_drive_the_model(self):
        self.tick()
        q0 = self.app.sim.q()
        np.testing.assert_allclose(q0[:5], 0, atol=1e-9)
        for j, d in enumerate([150, -200, 120, -90, 300]):
            self.bus.move(j, d)
        self.tick()
        dq = self.app.sim.q() - q0
        expected = self.cal.sign * np.array([150, -200, 120, -90, 300, 0]) * RAD_PER_COUNT
        np.testing.assert_allclose(dq, expected, atol=1e-9)

    def test_sign_is_applied(self):
        self.cal.sign[1] = -1
        self.tick()
        self.bus.move(1, 100)
        self.tick()
        self.assertAlmostEqual(self.app.sim.q()[1], -100 * RAD_PER_COUNT)

    def test_lost_keeps_last_pose_and_marks_it(self):
        self.bus.move(0, 200)
        self.tick()
        q_seen = self.app.sim.q()
        self.bus.unplugged = True
        self.tick(MAX_FAILS + 5)
        self.assertEqual(self.app.conn.state, LOST)
        np.testing.assert_allclose(self.app.sim.q(), q_seen)
        text = "\n".join(f"{a} {b}" for a, b in self.app.status_lines())
        self.assertIn("LOST", text)
        self.assertIn("(last seen)", text)
        self.assertIn("USB unplugged", text)
        self.assertIn("(last seen)", self.app.headless_line())
        # replug: live again, the pose follows again
        self.bus.unplugged = False
        self.bus.move(0, -400)
        self.tick(int(RETRY_S * 60) + 2)
        self.assertEqual(self.app.conn.state, CONNECTED)
        self.assertAlmostEqual(self.app.sim.q()[0], -200 * RAD_PER_COUNT)
        self.assertNotIn("(last seen)", "\n".join(b for _, b in self.app.status_lines()))

    def test_out_of_model_range_flag(self):
        self.tick()
        self.assertFalse(any(self.app.out_of_range()))
        # elbow beyond the model limit (+1.69 rad): 1.8 rad from the middle
        self.bus.move(2, int(1.8 / RAD_PER_COUNT))
        self.tick()
        self.assertTrue(self.app.out_of_range()[2])
        self.assertIn("OUT OF MODEL RANGE", dict(self.app.status_lines())["J3 elbow"])
        self.assertAlmostEqual(self.app.sim.q()[2], self.app.sim.hi[2])  # the model is clipped

    def test_reference_pose_override(self):
        self.bus.move(1, 300)
        self.app.show_model_pose(np.zeros(6), 4.0)
        self.tick()
        self.assertAlmostEqual(self.app.sim.q()[1], 0.0)
        self.clock.t += 5
        self.tick()
        self.assertAlmostEqual(self.app.sim.q()[1], 300 * RAD_PER_COUNT)

    def test_read_only(self):
        self.tick(100)
        self.assertEqual(self.bus.writes, [])


class TestTorqueOffFlow(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.bus.torque_on = [True] * 6
        self.conn = ArmConnection(open_bus=self.bus.opener(), clock=Clock())
        self.out = io.StringIO()
        self.say = lambda *a: print(*a, file=self.out)

    def test_not_connected(self):
        self.assertFalse(torque_off_flow(self.conn, ask=lambda p: "OFF", out=self.say))
        self.assertEqual(self.bus.writes, [])

    def test_cancel(self):
        self.conn.connect()
        self.assertFalse(torque_off_flow(self.conn, ask=lambda p: "off please", out=self.say))
        self.assertEqual(self.bus.writes, [])
        self.assertIn("DROP", self.out.getvalue())

    def test_confirmed(self):
        self.conn.connect()
        self.assertTrue(torque_off_flow(self.conn, ask=lambda p: " OFF\n", out=self.say))
        self.assertEqual(self.bus.writes, [("Torque_Enable", 0)])
        self.assertFalse(self.conn.torque_on)

    def test_already_off(self):
        self.bus.torque_on = [False] * 6
        self.conn.connect()
        self.assertTrue(torque_off_flow(self.conn, ask=lambda p: self.fail("asked"), out=self.say))
        self.assertEqual(self.bus.writes, [])


if __name__ == "__main__":
    unittest.main()
