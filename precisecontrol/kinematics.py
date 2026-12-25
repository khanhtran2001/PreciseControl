"""Forward and inverse kinematics of the SO-ARM101 tool point on the MuJoCo model.

Tool point (TCP) = the model's `gripperframe` site, between the jaw tips. Its x axis is the
approach direction of the gripper.

The arm has 5 joints. J5 (wrist roll) only spins the gripper, so the TCP position and the tool
pitch come from J1..J4: four joints for four numbers (x, y, z, pitch). That is why Cartesian
jog controls x, y, z and pitch, and wrist roll stays a direct joint jog.

Pitch is measured in the arm's vertical plane: 0 = gripper horizontal pointing away from the
base, -90 deg = pointing straight down. Measured that way it stays smooth through "straight down",
which is where precise top-down work happens.
"""
import numpy as np
import mujoco

from .config import DEFAULT_MODEL, JOINTS

ARM4 = [0, 1, 2, 3]  # joints that place the TCP


class Kinematics:
    def __init__(self, model_path=DEFAULT_MODEL, model=None):
        self.model = model if model is not None else mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        m = self.model
        jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        self.qadr = np.array([m.jnt_qposadr[i] for i in jid])
        self.lo = m.jnt_range[jid, 0].copy()
        self.hi = m.jnt_range[jid, 1].copy()
        self.sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "gripperframe")
        if self.sid < 0:
            raise ValueError("model has no 'gripperframe' site")

    def _set(self, q):
        self.data.qpos[:] = 0
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)

    def fk(self, q):
        """q (6,) -> (tcp position (3,), approach axis (3,))."""
        self._set(q)
        return self.data.site_xpos[self.sid].copy(), self.data.site_xmat[self.sid].reshape(3, 3)[:, 0].copy()

    def rotation(self, q):
        """3x3: the tool's axes, as columns, in base coordinates."""
        self._set(q)
        return self.data.site_xmat[self.sid].reshape(3, 3).copy()

    @staticmethod
    def pitch_of(p, a):
        r = np.array([p[0], p[1], 0.0])
        n = np.linalg.norm(r)
        r = r / n if n > 1e-6 else np.array([1.0, 0, 0])
        return float(np.arctan2(a[2], a @ r))

    def pose(self, q):
        """q (6,) -> (x, y, z, pitch) as a (4,) array."""
        p, a = self.fk(q)
        return np.array([*p, self.pitch_of(p, a)])

    def jacobian(self, q, eps=1e-6):
        """(4, 4) d(x, y, z, pitch) / d(J1..J4), by finite differences (the model is tiny)."""
        q = np.asarray(q, float)
        f0 = self.pose(q)
        J = np.zeros((4, 4))
        for k, j in enumerate(ARM4):
            dq = q.copy()
            dq[j] += eps
            d = self.pose(dq) - f0
            d[3] = (d[3] + np.pi) % (2 * np.pi) - np.pi
            J[:, k] = d / eps
        return J

    def ik(self, target, q0, iters=30, tol_pos=2e-5, tol_ang=np.deg2rad(0.05), damping=2e-3,
           weights=(1.0, 1.0, 1.0, 0.1)):
        """Damped least-squares IK for (x, y, z, pitch). Starts from q0 (the current pose), so the
        answer is the closest one and the motion stays smooth. J5 and the gripper are kept.

        weights: pitch error is scaled down (1 rad ~ 0.1 m) so position wins when both can't be met.
        Returns (q, pos_err_m, pitch_err_rad)."""
        q = np.array(q0, float)
        w = np.asarray(weights, float)
        target = np.asarray(target, float)
        lo, hi = self.lo[ARM4], self.hi[ARM4]
        for _ in range(iters):
            e = target - self.pose(q)
            e[3] = (e[3] + np.pi) % (2 * np.pi) - np.pi
            if np.linalg.norm(e[:3]) < tol_pos and abs(e[3]) < tol_ang:
                break
            J = self.jacobian(q) * w[:, None]
            ew = e * w
            dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(4), ew)
            # limit the step so one bad iteration can't swing the arm
            n = np.max(np.abs(dq))
            if n > 0.2:
                dq *= 0.2 / n
            q[ARM4] = np.clip(q[ARM4] + dq, lo, hi)
        e = target - self.pose(q)
        e[3] = (e[3] + np.pi) % (2 * np.pi) - np.pi
        return q, float(np.linalg.norm(e[:3])), float(abs(e[3]))
