"""Hidden bodies and a prescribed-motion MuJoCo torque transducer. No policy imports."""

from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from screw.plant import brick, vec

from .signal import COUNT


def layout(rng, n, grid):
    leaves = int(rng.integers(2, min(4, (n - 1) // 2) + 1))
    k = n - 2 * leaves
    parent = [-1]
    for i in range(1, k):
        open_nodes = sorted(set(range(i)) - set(parent))
        parent.append(
            int(rng.choice(open_nodes if len(open_nodes) == leaves else range(i)))
        )
    open_nodes = sorted(set(range(k)) - set(parent))
    for i in range(leaves):
        parent.extend(
            [
                open_nodes[i] if i < len(open_nodes) else int(rng.integers(k)),
                len(parent),
            ]
        )
    a = rng.uniform(-np.pi, np.pi, n)
    if grid:
        a = a[0] + rng.integers(4, size=n) * np.pi / 2
    for i in range(k + 1, n, 2):
        delta = np.pi / 2 if grid else rng.uniform(np.pi / 3, 2 * np.pi / 3)
        a[i] = a[i - 1] + delta * rng.choice([-1, 1])
    return np.array(parent), a, int(rng.choice(np.arange(k + 1, n, 2)))


class Machine:
    def __init__(self, seed, family, sigma):
        rng = np.random.default_rng(seed)
        twin = family in ("fork", "chain")
        self.seed, self.family, self.sigma = seed, family, sigma
        self.noise = np.random.default_rng(seed + 100700)
        n = self.n = 4 if twin else int(rng.integers(7, 13))
        if twin:
            a = rng.uniform(-np.pi, np.pi)
            parent = np.array([-1, 0, 1, int(family == "chain")])
            angles = a + np.array([1, 0, 1, 0]) * np.pi / 2
            tip = 2
        else:
            parent, angles, tip = layout(rng, n, family == "grid")
            a = rng.uniform(-np.pi, np.pi)
        label = rng.permutation(n)
        inv = np.argsort(label)
        self.parent = np.where(parent < 0, -1, label[parent])[inv]
        self.tip = int(label[tip])
        self.leaves = sorted(set(range(n)) - set(self.parent))
        self.p = rng.uniform(0.15, 0.25) * np.exp(1j * a)
        self.v = (rng.uniform(0.105, 0.19, n) * np.exp(1j * angles))[inv]
        self.mass = rng.uniform(0.40, 1.3, n)
        self.load = rng.uniform(0.8, 1.6)
        self.gain = rng.uniform(0.7, 1.4)
        self.offset, self.drag = rng.uniform(-0.1, 0.1), rng.uniform(0.01, 0.2)
        self.goal = (
            rng.uniform(0.105, 0.165) + 1j * rng.uniform(0.055, 0.12)
        ) * rng.choice([-1.0, 1.0])
        self.tick = 0
        self.record = []
        base = ET.Element("mujoco")
        ET.SubElement(base, "option", gravity="0 0 -9.81")
        world = ET.SubElement(base, "worldbody")
        rotor = ET.SubElement(world, "body", name="rotor")
        ET.SubElement(
            rotor,
            "joint",
            type="hinge",
            axis="0 0 1",
            armature=str(rng.uniform(0.02, 0.08)),
        )
        brick(rotor, rng, 2.0, np.zeros(3))
        nodes = {}
        for i, j in enumerate(label):
            node = ET.SubElement(
                rotor if parent[i] < 0 else nodes[label[parent[i]]],
                "body",
                name=f"b{j}",
            )
            nodes[j] = node
            axis = self.v[j] / abs(self.v[j])
            ET.SubElement(
                node,
                "joint",
                type="slide",
                name=f"q{j}",
                axis=vec([axis.real, axis.imag, 0]),
            )
            brick(
                node,
                rng,
                self.mass[j],
                np.zeros(3) if twin else rng.uniform(-0.16, 0.16, 3),
            )
        empty = mj.MjModel.from_xml_string(ET.tostring(base, encoding="unicode"))
        cargo = ET.SubElement(nodes[self.tip], "body", name="payload")
        brick(cargo, rng, self.load, [self.p.real, self.p.imag, 0.055])
        full = mj.MjModel.from_xml_string(ET.tostring(base, encoding="unicode"))
        self.devices = [(m, mj.MjData(m)) for m in (empty, full)]
        self.drive = np.zeros((n + 1, n + 1))
        self.drive[0, 0] = 1.0
        for i, s in enumerate(abs(self.v)):
            self.drive[full.joint(f"q{i}").dofadr[0], i + 1] = s

    def sense(self, cmd):
        loaded = self.tick >= COUNT + 1
        self.tick += len(cmd)
        if self.tick > (1 + int(loaded)) * (COUNT + 1):
            raise ValueError("record crosses dock")
        m, d = self.devices[loaded]
        y = np.empty(len(cmd))
        for i, (p, v, a) in enumerate(cmd @ self.drive.T):
            d.qpos[:], d.qvel[:], d.qacc[:] = p, v, a
            mj.mj_inverse(m, d)
            y[i] = self.gain * d.qfrc_inverse[0] + self.offset + self.drag * v[0]
        y += self.noise.normal(scale=self.sigma, size=len(y))
        self.record.append((cmd.copy(), y.copy()))
        return y

    def errors(self, q, goal):
        m, d = self.devices[1]
        d.qpos[:] = self.drive @ np.r_[2 * np.pi, q]
        mj.mj_kinematics(m, d)
        # All joint frames coincide with the rotor at zero. Fixed marker offsets cancel.
        err = []
        for i in self.leaves:
            x, y = d.body(f"b{i}").xpos[:2]
            err.append(abs(complex(x, y) / self.p - (goal if i == self.tip else -goal)))
        return np.array(err)
