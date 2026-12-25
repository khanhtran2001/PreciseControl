import json
import struct
import unittest
import urllib.request

import numpy as np

from precisecontrol.__main__ import demo_pad
from precisecontrol.today.controller import Controller
from precisecontrol.ui.dashboard import Dashboard
from precisecontrol.inputs.gamepad import ScriptedPad
from precisecontrol.today.jog import Jogger
from precisecontrol.kinematics import Kinematics
from precisecontrol.sim import SimTwin

from .helpers import needs_model


def post(base, msg, **headers):
    r = urllib.request.Request(base + "/api/command", json.dumps(msg).encode(),
                               {"Content-Type": "application/json", **headers})
    return json.loads(urllib.request.urlopen(r, timeout=5).read())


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
            self.assertIn(b"loadModel", get("/view3d.js"))
            for bad in ("/vendor/../dashboard.py", "/../dashboard.py", "/nothing.js"):
                with self.assertRaises(urllib.error.HTTPError):
                    get(bad)
            with self.assertRaises(urllib.error.HTTPError):  # today's page is read-only
                post(base, {"kind": "estop"})
        finally:
            dash.stop()

    def test_page_requests_reach_the_program_but_not_from_other_sites(self):
        sim = SimTwin()
        ctl = type("App", (), {"sim": sim})()
        got = []
        dash = Dashboard(ctl, port=0, on_command=lambda m: got.append(m) or {"refused": "no"}).start()
        base = f"http://127.0.0.1:{dash.server.server_address[1]}"
        try:
            self.assertEqual(post(base, {"kind": "estop"}), {"refused": "no"})
            self.assertEqual(got, [{"kind": "estop"}])
            for h in ({"Origin": "http://evil.example"}, {"Content-Type": "text/plain"}):
                with self.assertRaises(urllib.error.HTTPError):
                    post(base, {"kind": "estop"}, **h)
            self.assertEqual(len(got), 1)
        finally:
            dash.stop()
