import unittest

import numpy as np

from precisecontrol.__main__ import demo_pad
from precisecontrol.today.jog import Jogger
from precisecontrol.sim import SimTwin

from .helpers import needs_model, pad


@needs_model
class TestSim(unittest.TestCase):
    def test_twin_tracks_jog_target(self):
        sim = SimTwin()
        jog = Jogger(sim.lo, sim.hi, np.zeros(6))
        sim.reset(jog.target)
        for _ in range(200):  # 2 s of J2 up at "fine"
            sim.set_target(jog.update(pad(ly=1.0, rb=True), 0.01))
            sim.step(0.01)
        for _ in range(100):  # settle
            sim.step(0.01)
        self.assertGreater(jog.target[1], 0.25)
        self.assertLess(abs(sim.q()[1] - jog.target[1]), np.deg2rad(2.0))

    def test_demo_script_runs(self):
        sim = SimTwin()
        jog = Jogger(sim.lo, sim.hi, np.zeros(6))
        sim.reset(jog.target)
        for k in range(600):
            sim.set_target(jog.update(demo_pad(k * 0.01), 0.01))
            sim.step(0.01)
        self.assertTrue(np.all(np.isfinite(sim.q())))
