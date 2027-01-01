"""Fixed-base plant. The only live signals leaving Drive are port readings."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from screw.plant import brick, vec


class Machine:
    def __init__(self, seed, working=None):
        rng = np.random.default_rng(seed)
        m = int(rng.integers(7, 10)) if working is None else working
        n = self.n = m + int(rng.integers(2, 5))
        labels = rng.permutation(n)
        self.path = labels[:m]
        self.parent = np.full(n, -1)
        self.kind = np.zeros(n, int)
        self.W, self.V = np.zeros((2, n, 3))
        root = ET.Element("mujoco")
        world = ET.SubElement(root, "worldbody")
        bodies = [world]
        columns = []
        for i, j in enumerate(labels):
            k = i if i < m else int(rng.integers(i + 1))
            if k > 0:
                self.parent[j] = labels[k - 1]
            node = ET.SubElement(bodies[k], "body")
            bodies.append(node)
            a = rng.normal(size=3)
            a /= np.linalg.norm(a)
            x = rng.uniform(-0.23, 0.23, 3)
            gain = rng.choice([-1.0, 1.0]) * rng.uniform(0.70, 1.18)
            h = self.kind[j] = rng.choice([1, 2, 3], p=[0.22, 0.50, 0.28])
            if h != 1:
                ET.SubElement(
                    node,
                    "joint",
                    name=f"d{len(columns)}",
                    type="hinge",
                    pos=vec(x),
                    axis=vec(a),
                )
                columns.append((j, gain))
                self.W[j] = a * gain
                self.V[j] = np.cross(x, a) * gain
            if h != 2:
                pitch = (
                    rng.uniform(0.10, 0.22)
                    if h == 1
                    else rng.choice([-1.0, 1.0]) * rng.uniform(0.04, 0.11)
                )
                ET.SubElement(
                    node, "joint", name=f"d{len(columns)}", type="slide", axis=vec(a)
                )
                columns.append((j, gain * pitch))
                self.V[j] += a * (gain * pitch)
            brick(node, rng, rng.uniform(0.32, 1.25), rng.uniform(-0.19, 0.19, 3))
        self.empty = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.map = np.zeros((self.empty.nv, n))
        for idx, (j, g) in enumerate(columns):
            self.map[self.empty.joint(f"d{idx}").dofadr.item(), j] = g
        self.mass = rng.uniform(0.5, 1.8)
        self.home = rng.uniform(-0.18, 0.18, 3)
        cargo = ET.SubElement(bodies[m], "body", name="load", pos=vec(self.home))
        brick(cargo, rng, self.mass, np.zeros(3))
        self.full = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.cargo = self.full.body("load").id
        self.armature = rng.uniform(0.017, 0.036, n)
        self.viscous = rng.uniform(0.01, 0.12, n)
        self.offset = rng.uniform(-0.12, 0.12, n)
        self.goal = rng.uniform(0.022, 0.040)
        self.scorer = mj.MjData(self.full)

    def pose(self, q):
        d = self.scorer
        d.qpos[:] = self.map @ q
        mj.mj_kinematics(self.full, d)
        return d.xpos[self.cargo].copy(), d.xmat[self.cargo].reshape(3, 3).copy()

    def score(self, q, start):
        p, R = self.pose(q)
        dt = p - start[0] - [0.0, 0.0, self.goal]
        return np.array(
            [
                np.linalg.norm(dt),
                Rotation.from_matrix(start[1].T @ R).magnitude(),
                dt[2],
                np.linalg.norm(dt[:2]),
            ]
        )


class Drive:
    dt = 0.001

    def __init__(self, plant, seed, eps=0.0001):
        self.r = plant
        self.sensor = np.random.default_rng(seed)
        self.eps = eps
        self.m = plant.empty
        self.d = mj.MjData(self.m)
        self.q = np.zeros(plant.n)
        self.v = np.zeros(plant.n)
        self.raw = np.empty((self.m.nv, self.m.nv))
        self.peak = 0.0

    def couple(self):
        self.m = self.r.full
        self.d = mj.MjData(self.m)

    def step(self, qref, extra=0.0, kp=4200.0, kd=55.0):
        dt = self.dt
        r = self.r
        n = r.n
        q, v = self.q, self.v
        self.d.qpos[:] = r.map @ q
        self.d.qvel[:] = r.map @ v
        mj.mj_forward(self.m, self.d)
        mj.mj_fullM(self.m, self.d, self.raw)
        M = r.map.T @ self.raw @ r.map
        M.flat[:: n + 1] += r.armature
        b = r.map.T @ self.d.qfrc_bias + r.viscous * v
        rhs = M @ v + dt * (kp * (qref - q) + extra - b)
        M.flat[:: n + 1] += dt * kd + kp * dt**2
        self.v = np.linalg.solve(M, rhs)
        self.q = q + dt * self.v
        torque = kp * (qref - self.q) - kd * self.v + extra
        self.peak = max(self.peak, np.max(abs(torque)))
        return np.stack(
            [q, v, torque + r.offset + self.sensor.uniform(-self.eps, self.eps, n)]
        )

    def trace(self, stroke):
        return np.stack([self.step(ref) for ref in stroke])
