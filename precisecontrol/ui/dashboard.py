"""Control dashboard: a web page showing the twin in 3D, the mode, the selected joint, the axis
locks, joint angles against their limits, the tool point, and events.

    python -m precisecontrol --dashboard             # sim, viewer window + dashboard
    python -m precisecontrol --dashboard --headless  # dashboard only
    python -m precisecontrol --real armed --dashboard

Then open http://localhost:8766. Standard library server, no extra packages, works offline
(three.js 0.160, MIT, is vendored in web/vendor).

The page shows state. It can only send requests if the program passes on_command, which decides
and answers; today's program does not, so its page is read-only.
"""
import json
import os
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import mujoco

WEB = os.path.join(os.path.dirname(__file__), "web")
VISUAL_GROUP = 2
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8"}


class Dashboard:
    def __init__(self, ctl, host="127.0.0.1", port=8766, every=4, page="index.html", on_command=None):
        """on_command(dict) -> dict: gets each JSON request the page posts, returns the answer.
        It runs on a web server thread."""
        self.page, self.on_command = page, on_command
        self.ctl = ctl
        m = ctl.sim.model
        self.model = m
        self.geoms = [i for i in range(m.ngeom)
                      if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[i] == VISUAL_GROUP]
        if not self.geoms:  # some models put visuals in another group
            self.geoms = [i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
        self.meshes = sorted({int(m.geom_dataid[i]) for i in self.geoms})
        self._mesh_bin = {}
        self.every = every
        self._n = 0
        self._lock = threading.Lock()
        self._state = b"{}"
        self.host, self.port = host, port
        self.server = None

    # --- data -----------------------------------------------------------------------------
    def model_json(self):
        m = self.model
        return {
            "meshes": [{"id": k, "name": m.mesh(k).name} for k in self.meshes],
            "geoms": [{"id": i, "mesh": int(m.geom_dataid[i]),
                       "body": m.body(m.geom_bodyid[i]).name,
                       "rgba": [float(x) for x in m.geom_rgba[i]]} for i in self.geoms],
        }

    def mesh_bin(self, k):
        if k not in self._mesh_bin:
            m = self.model
            va, vn = m.mesh_vertadr[k], m.mesh_vertnum[k]
            fa, fn = m.mesh_faceadr[k], m.mesh_facenum[k]
            v = np.ascontiguousarray(m.mesh_vert[va:va + vn], np.float32)
            f = np.ascontiguousarray(m.mesh_face[fa:fa + fn], np.uint32)
            self._mesh_bin[k] = struct.pack("<II", vn, fn) + v.tobytes() + f.tobytes()
        return self._mesh_bin[k]

    def update(self, ctl):
        """Call after each control tick (from the control thread)."""
        self._n += 1
        if self._n % self.every:
            return
        d = ctl.sim.data
        snap = ctl.snapshot()
        snap["poses"] = [[*map(float, d.geom_xpos[i]), *map(float, d.geom_xmat[i])] for i in self.geoms]
        blob = json.dumps(snap, default=_default).encode()
        with self._lock:
            self._state = blob

    def state(self):
        with self._lock:
            return self._state

    # --- server ---------------------------------------------------------------------------
    def start(self):
        dash = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body, ctype, cache=False):
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "max-age=3600" if cache else "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                p = self.path.split("?")[0]
                try:
                    if p == "/":
                        p = "/" + dash.page
                    name, ext = p[1:], os.path.splitext(p)[1]
                    if ext in TYPES and name in os.listdir(WEB):
                        return self._send(_read(os.path.join(WEB, name)), TYPES[ext])
                    if p.startswith("/vendor/") and p.count("/") == 2:
                        name = p.rsplit("/", 1)[1]
                        if name in os.listdir(os.path.join(WEB, "vendor")) and name.endswith(".js"):
                            return self._send(_read(os.path.join(WEB, "vendor", name)),
                                              "text/javascript; charset=utf-8", cache=True)
                    if p == "/api/model":
                        return self._send(json.dumps(dash.model_json()).encode(), "application/json")
                    if p.startswith("/api/mesh/"):
                        k = int(p.rsplit("/", 1)[1])
                        if k not in dash.meshes:
                            raise KeyError(k)
                        return self._send(dash.mesh_bin(k), "application/octet-stream", cache=True)
                    if p == "/api/state":
                        return self._send(dash.state(), "application/json")
                except (KeyError, ValueError):
                    pass
                self.send_error(404)

            def do_POST(self):
                # JSON only, same page only: another website open in the browser can't send commands
                origin = self.headers.get("Origin")
                same = origin is None or origin.split("//")[-1] == self.headers.get("Host")
                if (self.path != "/api/command" or dash.on_command is None or not same
                        or self.headers.get("Content-Type") != "application/json"):
                    return self.send_error(403)
                try:
                    n = min(int(self.headers.get("Content-Length", 0)), 10_000)
                    msg = json.loads(self.rfile.read(n))
                    if not isinstance(msg, dict):
                        raise ValueError
                except ValueError:
                    return self.send_error(400)
                self._send(json.dumps(dash.on_command(msg), default=_default).encode(), "application/json")

        self.server = ThreadingHTTPServer((self.host, self.port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(f"Dashboard: http://{self.host if self.host != '0.0.0.0' else 'localhost'}:{self.port}")
        return self

    def stop(self):
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()


def _read(path):
    with open(path, "rb") as f:
        return f.read()


def _default(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o))
