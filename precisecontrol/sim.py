"""MuJoCo twin of the SO-ARM101.

The twin runs the real physics model (position servos) and follows a 6-joint target in
radians, in the "new calibration" frame of so101_new_calib.xml (zero = middle of the range).
"""
import numpy as np
import mujoco

from .config import DEFAULT_MODEL, JOINTS


class SimTwin:
    def __init__(self, model_path=DEFAULT_MODEL):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        m = self.model
        jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        if min(jid) < 0:
            raise ValueError(f"{model_path} is missing one of the joints {JOINTS}")
        self.qadr = np.array([m.jnt_qposadr[i] for i in jid])
        self.lo = m.jnt_range[jid, 0].copy()
        self.hi = m.jnt_range[jid, 1].copy()
        self.act = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, j) for j in JOINTS])
        self.viewer = None

    # --- state ---------------------------------------------------------------------------
    def q(self):
        """Present joint positions (6,), rad."""
        return self.data.qpos[self.qadr].copy()

    def reset(self, q):
        q = np.clip(np.asarray(q, float), self.lo, self.hi)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qadr] = q
        self.data.ctrl[self.act] = q
        mujoco.mj_forward(self.model, self.data)

    def set_target(self, q):
        self.data.ctrl[self.act] = np.clip(np.asarray(q, float), self.lo, self.hi)

    def step(self, dt):
        n = max(1, int(round(dt / self.model.opt.timestep)))
        for _ in range(n):
            mujoco.mj_step(self.model, self.data)

    def show_pose(self, q):
        """Mirror mode: put the twin exactly at q (e.g. the real arm's measured joints)."""
        self.data.qpos[self.qadr] = np.clip(np.asarray(q, float), self.lo, self.hi)
        self.data.qvel[:] = 0
        self.data.ctrl[self.act] = self.data.qpos[self.qadr]
        mujoco.mj_forward(self.model, self.data)

    # --- viewer --------------------------------------------------------------------------
    def open_viewer(self):
        import mujoco.viewer
        self.viewer = mujoco.viewer.launch_passive(
            self.model, self.data, show_left_ui=False, show_right_ui=False)
        cam = self.viewer.cam
        cam.azimuth, cam.elevation, cam.distance = 135, -25, 0.75
        cam.lookat[:] = [0.15, 0.0, 0.12]
        return self.viewer

    def viewer_running(self):
        return self.viewer is not None and self.viewer.is_running()

    def sync_viewer(self, status_lines=None, markers=()):
        """Redraw. status_lines: list of (left, right) text rows. markers: list of
        (pos(3), rgba(4), size) spheres drawn on top (target point, locked axes, ...)."""
        v = self.viewer
        if v is None:
            return
        with v.lock():
            scn = v.user_scn
            scn.ngeom = 0
            for pos, rgba, size in markers:
                if scn.ngeom >= scn.maxgeom:
                    break
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                    np.array([size, 0, 0]), np.asarray(pos, float),
                                    np.eye(3).flatten(), np.asarray(rgba, np.float32))
                scn.ngeom += 1
            if status_lines and hasattr(v, "set_texts"):
                left = "\n".join(a for a, _ in status_lines)
                right = "\n".join(b for _, b in status_lines)
                v.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              left, right)])
        v.sync()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None


class SimArm:
    """The simulated arm as a contracts.ports.Arm: drop-in for the real one."""
    kind = "sim"

    def __init__(self, sim):
        self.sim = sim

    def read(self):
        return self.sim.q()

    def send(self, q_goal, dt):
        self.sim.set_target(q_goal)
        self.sim.step(dt)

    def status(self):
        return "CONNECTED", "simulation"

    def close(self):
        self.sim.close()
