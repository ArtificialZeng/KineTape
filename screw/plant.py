"""Independent MuJoCo reaction rig. The moving base and locked poses are prescribed."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


def vec(x):
    return " ".join(map(str, x))


def brick(node, rng, mass, com):
    # Positive principal moments of a randomly oriented solid ellipsoid.
    s = rng.uniform(0.04, 0.135, 3) ** 2
    moments = mass * (s.sum() - s) / 5
    ET.SubElement(
        node,
        "inertial",
        mass=str(mass),
        pos=vec(com),
        diaginertia=vec(moments),
        quat=vec(Rotation.random(random_state=rng).as_quat(scalar_first=True)),
    )


class Rig:
    def __init__(self, seed, noise=0.0001):
        rng = np.random.default_rng(seed)
        n = self.n = int(rng.integers(4, 8))
        m = int(rng.integers(3, min(n, 5) + 1))
        labels = rng.permutation(n)
        self.active = labels[:m]
        self.sensor = np.random.default_rng(367 * seed)
        self.noise = noise
        self.bias = rng.uniform(-0.05, 0.05, n + 6)
        self.kind = np.zeros(n, int)
        self.W, self.V = np.zeros((2, n, 3))
        root = ET.Element("mujoco")
        world = ET.SubElement(root, "worldbody")
        base = ET.SubElement(world, "body", name="platform")
        ET.SubElement(base, "freejoint")
        brick(base, rng, 3.0, np.zeros(3))
        nodes = [base]
        # Each column maps one motor to one or two simulator DOFs.
        columns = []
        for i, label in enumerate(labels):
            parent = nodes[-1] if i < m else nodes[int(rng.integers(len(nodes)))]
            node = ET.SubElement(parent, "body", name=f"joint{i}")
            nodes.append(node)
            kind = self.kind[label] = int(rng.integers(1, 4))
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            pivot = rng.uniform(-0.14, 0.14, 3)
            gain = rng.choice([-1.0, 1.0]) * rng.uniform(0.69, 1.12)
            if kind != 1:
                ET.SubElement(
                    node,
                    "joint",
                    name=f"drive{len(columns)}",
                    type="hinge",
                    pos=vec(pivot),
                    axis=vec(axis),
                )
                columns.append((label, gain))
                self.W[label] = axis * gain
                self.V[label] = np.cross(pivot, axis) * gain
            if kind != 2:
                pitch = (
                    rng.uniform(0.08, 0.18)
                    if kind == 1
                    else rng.choice([-1.0, 1.0]) * rng.uniform(0.035, 0.1)
                )
                ET.SubElement(
                    node,
                    "joint",
                    name=f"drive{len(columns)}",
                    type="slide",
                    axis=vec(axis),
                )
                columns.append((label, gain * pitch))
                self.V[label] += axis * (gain * pitch)
            brick(node, rng, rng.uniform(0.40, 1.4), rng.uniform(-0.15, 0.15, 3))
        self.map = np.zeros((len(columns), n))
        self.m0 = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        for k, (label, g) in enumerate(columns):
            row = self.m0.joint(f"drive{k}").dofadr.item() - 6
            self.map[row, label] = g
        self.mass = rng.uniform(0.5, 1.45)
        self.lever = rng.uniform(-0.17, 0.17, 3)
        cargo = ET.SubElement(nodes[m], "body", name="cargo", pos=vec(self.lever))
        brick(cargo, rng, self.mass, np.zeros(3))
        self.m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.cargo = self.m.body("cargo").id
        self.d0, self.d = mj.MjData(self.m0), mj.MjData(self.m)
        goal = np.zeros(n)
        goal[self.active] = rng.choice([-1.0, 1.0], m) * rng.uniform(0.12, 0.36, m)
        self.goal = self.pose(goal)
        self.d.qpos[7:] = 0.0

    def pose(self, q):
        d = self.d
        d.qpos[:7] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        d.qpos[7:] = self.map @ q
        mj.mj_kinematics(self.m, d)
        return d.xpos[self.cargo].copy(), d.xmat[self.cargo].reshape(3, 3).copy()

    def measure(self, R, position, velocity, linear, omega, alpha, q=None):
        """Ideal locked effort sensors plus constant offsets and uniform noise."""
        m, d = (self.m0, self.d0) if q is None else (self.m, self.d)
        d.qpos[:3] = position
        d.qpos[3:7] = Rotation.from_matrix(R).as_quat(scalar_first=True)
        if q is not None:
            d.qpos[7:] = self.map @ q
        d.qvel[:3] = velocity
        d.qvel[3:6] = omega
        d.qacc[:3] = linear
        d.qacc[3:6] = alpha
        mj.mj_inverse(m, d)
        u = d.qfrc_inverse
        f = np.r_[R.T @ u[:3], u[3:6], self.map.T @ u[6:]]
        return f + self.bias + self.sensor.uniform(-self.noise, self.noise, len(f))


def motion(loaded=False, N=361):
    """Analytic angular velocity and acceleration in the moving base frame."""
    # Traverse a multisine path with zero velocity and acceleration at both docks.
    s = np.linspace(0.0, 1.0, N)
    z = 2 * np.pi * s
    t = 3.6 * (s - np.sin(z) / (2 * np.pi))
    dt = (1.0 - np.cos(z))[:, None]
    ddt = (2 * np.pi / 3.6 * np.sin(z))[:, None]
    f = np.array([4.3, 6.4, 8.9])
    h = np.array([10.2, 3.7, 5.4])
    if loaded:
        f, h = np.array([5.7, 8.4, 5.1]), np.array([8.7, 3.8, 7.6])
    a = t[:, None] * f
    b = t[:, None] * h
    q = 0.216 * np.sin(a) + 0.115 * np.cos(b)
    dq = 0.216 * f * np.cos(a) - 0.115 * h * np.sin(b)
    ddq = -0.216 * f * f * np.sin(a) - 0.115 * h * h * np.cos(b)
    ddq = ddq * dt**2 + dq * ddt
    dq = dq * dt
    R = np.tile(np.eye(3), (N, 1, 1))
    w, dw = np.zeros((2, N, 3))
    for j, axis in enumerate(np.eye(3)):
        step = Rotation.from_rotvec(q[:, j, None] * axis).as_matrix()
        R = R @ step
        z = dq[:, j, None] * axis
        old = (step.transpose(0, 2, 1) @ w[:, :, None])[:, :, 0]
        dw = (
            (step.transpose(0, 2, 1) @ dw[:, :, None])[:, :, 0]
            + np.cross(old, z)
            + ddq[:, j, None] * axis
        )
        w = old + z
    freq = np.array([7.3, 5.1, 6.8])
    ripple = 0.042 * np.sin(t[:, None] * freq)
    p = ripple + t[:, None] * [0.07, 0.04, 0.03]
    vel = 0.042 * freq * np.cos(t[:, None] * freq) + [0.07, 0.04, 0.03]
    acc = -ripple * freq**2 * dt**2 + vel * ddt
    # Base frame continuity between the reach and the loaded trip.
    R = R[0].T @ R
    if loaded:
        R0, p0, *_ = motion(N=N)
        R = R0[-1] @ R
        p = p0[-1] + p[:, [2, 0, 1]]
        vel = vel[:, [2, 0, 1]]
        acc = acc[:, [2, 0, 1]]
    return R, p, vel * dt, acc, w, dw
