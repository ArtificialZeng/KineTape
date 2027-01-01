"""Motor dynamics in the simulator. Inertia and bias are private to the plant."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


class Servo:
    """Implicit PD step at a fixed base attitude, with motor armature."""

    def __init__(self, rig, up):
        self.r = rig
        self.d = mj.MjData(rig.m)
        self.d.qpos[3:7] = Rotation.align_vectors([[0.0, 0.0, 1.0]], [up])[0].as_quat(
            scalar_first=True
        )
        self.q = np.zeros(rig.n)
        self.v = np.zeros(rig.n)
        self.eye = np.eye(rig.n)
        self.full = np.empty((rig.m.nv, rig.m.nv))
        self.last = np.zeros(rig.n)
        self.peak = 0.0

    def step(self, goal, dt=0.002):
        K, D = 14000.0, 135.0
        r, d = self.r, self.d
        d.qpos[7:] = r.map @ self.q
        d.qvel[6:] = r.map @ self.v
        mj.mj_forward(r.m, d)
        mj.mj_fullM(r.m, d, self.full)
        M = r.map.T @ self.full[6:, 6:] @ r.map + 0.025 * self.eye
        bias = r.map.T @ d.qfrc_bias[6:]
        self.v = np.linalg.solve(
            M + (dt * D + K * dt**2) * self.eye,
            M @ self.v + dt * (K * (goal - self.q) - bias),
        )
        self.q += dt * self.v
        self.last = K * (goal - self.q) - D * self.v
        self.peak = max(self.peak, np.max(abs(self.last)))

    def drive(self, goal):
        initial = self.q.copy()
        for x in np.linspace(0.0, 1.0, 451)[1:]:
            self.step(initial + (goal - initial) * (10 + x * (-15 + 6 * x)) * x**3)
        for _ in range(225):
            self.step(goal)
        return self.q.copy(), self.last + self.r.bias[6:] + self.r.sensor.uniform(
            -self.r.noise, self.r.noise, len(goal)
        )

    def hold(self, goal):
        log = [self.q.copy()]
        for _ in range(100):
            self.step(goal)
            log.append(self.q.copy())
        return np.array(log)
