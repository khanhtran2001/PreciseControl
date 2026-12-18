import json
import struct
import unittest
import urllib.request

import numpy as np

from precisecontrol.__main__ import demo_pad
from precisecontrol.controller import Controller
from precisecontrol.dashboard import Dashboard
from precisecontrol.gamepad import ScriptedPad
from precisecontrol.jog import Jogger
from precisecontrol.kinematics import Kinematics
from precisecontrol.sim import SimTwin

from .helpers import needs_model


@needs_model
class TestDashboard(unittest.TestCase):
    def test_serves_page_model_mesh_and_state(self):
        sim = SimTwin()
        jog = Jogger(sim.lo, sim.hi, np.zeros(6), kin=Kinematics(model=sim.model))
        ctl = Controller(sim, jog, ScriptedPad(demo_pad))
        ctl.start()
        dash = Dashboard(ctl, port=0, every=1).start()
        base = f"http://127.0.0.1:{dash.server.server_address[1]}"
        try:
            for _ in range(5):
                ctl.tick(0.01)
                dash.update(ctl)
            get = lambda p: urllib.request.urlopen(base + p, timeout=5).read()
            self.assertIn(b"PreciseControl", get("/"))
            self.assertGreater(len(get("/vendor/three.module.min.js")), 100000)
            model = json.loads(get("/api/model"))
            self.assertGreater(len(model["geoms"]), 5)
            nv, nf = struct.unpack("<II", get(f"/api/mesh/{model['meshes'][0]['id']}")[:8])
            self.assertGreater(nv, 0)
            s = json.loads(get("/api/state"))
            self.assertEqual(len(s["poses"]), len(model["geoms"]))
            self.assertEqual(len(s["joints"]), 6)
            self.assertIn(s["jog"]["mode"], ("joint", "cartesian"))
            with self.assertRaises(urllib.error.HTTPError):
                get("/vendor/../dashboard.py")
        finally:
            dash.stop()
