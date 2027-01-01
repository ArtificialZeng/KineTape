"""Hidden 6-DoF MuJoCo evaluator. Continuous state across grip changes."""

from xml.etree import ElementTree as E

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation


def vec(x):
    return " ".join(map(str, x))


def rot(q):
    return Rotation.from_quat(q, scalar_first=True).as_matrix()


class Rig:
    def __init__(
        self, seed, n=6, noise=0.001, flat=False, slide=False, serial=False, mount=None
    ):
        self.n = n
        self.sensor = np.random.default_rng(seed + 873943)
        self.bias = self.sensor.normal(0, 0.13, 3)
        self.noise = noise
        rng = np.random.default_rng(seed)

        def unit(k):
            x = rng.normal(size=k)
            return x / np.linalg.norm(x)

        root = E.Element("mujoco")
        E.SubElement(root, "option", gravity="0 0 0", integrator="RK4", timestep=".002")
        world = E.SubElement(root, "worldbody")
        base = E.SubElement(world, "body", name="root")
        E.SubElement(base, "freejoint")
        E.SubElement(base, "site", name="imu")
        sensor = E.SubElement(root, "sensor")

        E.SubElement(sensor, "framequat", objtype="site", objname="imu")
        servo = E.SubElement(root, "actuator")
        self.parent = np.full(n, -1, int)
        self.axes = np.zeros((n, 3))
        nodes = {-1: base}

        def inertial(node, m, size, pos):
            E.SubElement(
                node,
                "inertial",
                mass=str(m),
                pos=vec(pos),
                quat=vec(unit(4)),
                diaginertia=vec(size * rng.uniform(0.85, 1.15, 3)),
            )

        mass = rng.uniform(3.0, 6.0)
        inertial(base, mass, 0.15, rng.normal(0, 0.06, 3))
        order = rng.permutation(n)
        for k, j in enumerate(order):
            parent = rng.choice([-1, *order[:k]])
            if serial and k:
                parent = order[k - 1]
            self.parent[j] = parent
            nodes[j] = E.SubElement(
                nodes[parent],
                "body",
                name=f"part{j}",
                pos=vec(rng.normal(0, 0.095, 3)),
                quat=vec(unit(4)),
            )
            E.SubElement(
                nodes[j],
                "joint",
                name=f"p{j}",
                type="hinge",
                axis=vec(unit(3)),
                armature=".14",
            )
            m = rng.uniform(0.4, 1.3)
            mass += m
            inertial(nodes[j], m, 0.017, rng.normal(0, 0.091, 3))
        for j in range(n):
            E.SubElement(
                servo, "position", joint=f"p{j}", kp="1400", kv="58", timeconst=".031"
            )
        self.holder = int(rng.integers(n))
        if serial:
            self.holder = int(order[-1])
        if mount is not None:
            self.holder = int(mount)
        self.p = rng.normal(0, 0.17, 3)
        self.theta = rng.uniform(0.15, 0.36)
        payload = mass * self.theta / (1 - self.theta)

        def build():
            model = mj.MjModel.from_xml_string(E.tostring(root, encoding="unicode"))
            data = mj.MjData(model)
            mj.mj_forward(model, data)
            return model, data

        if flat:
            for node in nodes.values():
                node.set("quat", "1 0 0 0")
                if "pos" in node.attrib:
                    node.set(
                        "pos", vec([*np.fromstring(node.get("pos"), sep=" ")[:2], 0])
                    )
                for joint in node.findall("joint"):
                    joint.set("axis", "0 0 1")
                I = node.find("inertial")
                I.set("quat", "1 0 0 0")
                I.set("pos", vec([*np.fromstring(I.get("pos"), sep=" ")[:2], 0]))
            self.p[2] = 0
        self.empty_xml = E.tostring(root, encoding="unicode")
        self.modes = [build()]
        m, d = self.modes[0]
        self.idx = np.array([m.joint(f"p{i}").qposadr[0] for i in range(n)])
        self.axes = np.array([d.joint(f"p{i}").xaxis.copy() for i in range(n)])
        self.c = d.subtree_com[m.body("root").id].copy()
        cargo = E.SubElement(base, "body", name="load", pos=vec(self.p))
        inertial(cargo, payload, 0.032, np.zeros(3))
        if flat:
            cargo.find("inertial").set("quat", "1 0 0 0")
        self.modes.append(build())
        base.remove(cargo)
        nodes[self.holder].append(cargo)
        h = d.body(f"part{self.holder}")
        R = h.xmat.reshape(3, 3)
        cargo.set("pos", vec(R.T @ (self.p - h.xpos)))
        cargo.set("quat", vec(Rotation.from_matrix(R.T).as_quat(scalar_first=True)))
        if slide:
            E.SubElement(
                cargo,
                "joint",
                name="flex",
                type="slide",
                axis=vec(unit(3)),
                stiffness="1100",
                damping="88",
            )
        self.loaded_xml = E.tostring(root, encoding="unicode")
        self.modes.append(build())
        self.state = np.r_[0, d.qpos, d.qvel, d.act]
        self.mode = 0
        self.command = np.zeros(n)
        self.raw = []
        self.truth = []
        self.events = []
        self.peak = 0.0
        self.route = 0.0
        self.slide_at = None
        self.shift = []
        self.vel = []
        self.seed = seed
        self.flex = slide
        self.goal = np.random.default_rng(self.seed + 571980).normal(size=3)
        self.goal *= 0.020 / np.linalg.norm(self.goal)

    def latch(self):
        assert self.mode < 2 and not np.any(self.command)
        self.events.append(float(np.linalg.norm(self.state[1 + self.idx])))
        self.mode += 1
        m, d = self.modes[self.mode]
        if m.nq != self.modes[0][0].nq:
            self.flexidx = m.joint("flex").qposadr[0]
            self.state = np.insert(self.state, 1 + self.flexidx, 0.0)
            self.state = np.insert(
                self.state, 1 + m.nq + m.joint("flex").dofadr[0], 0.0
            )
        self.idx = np.array([m.joint(f"p{i}").qposadr[0] for i in range(self.n)])
        self.origin = self.state[1:4].copy()
        self.frame = rot(self.state[4:8])
        self.vel.append(float(np.linalg.norm(self.state[1 + m.nq : 1 + m.nq + m.nv])))
        if self.mode == 2:
            d.qpos[:] = self.state[1 : 1 + m.nq]
            mj.mj_forward(m, d)
            self.jump = float(np.linalg.norm(d.body("load").xpos - self.truth[-1][-1]))
            self.offset = self.frame.T @ (d.body("load").xpos - self.origin)

    def move(self, target):
        m, d = self.modes[self.mode]
        assert target.shape == (self.n,) and np.max(abs(target)) <= 0.85
        f = np.clip(np.arange(660) / 230, 0, 1)
        u = (
            self.command
            + (target - self.command) * (f**3 * (10 - 15 * f + 6 * f**2))[:, None]
        )
        if self.mode == 1:
            u += (
                0.12
                * np.sin(np.pi * f[:, None]) ** 3
                * np.cos(np.arange(self.n))[None, :]
            )
        if self.flex and self.mode == 2 and self.slide_at is not None:
            m.qpos_spring[self.flexidx] = 0.009
        x, s = rollout(m, d, self.state, u)
        first = self.state.copy()
        self.state = x[0, -1].copy()
        self.command = target.copy()
        q = self.state[1 + self.idx]
        # Interval-average specific force expressed in the starting IMU axes.
        v = 1 + m.nq
        dv = np.diff(np.vstack((first[v : v + 3], x[0, :, v : v + 3])), axis=0)
        att = s[0]
        a = (
            np.einsum("tji,tj->ti", rot(att), dv) / 0.002
            + self.bias
            + self.sensor.normal(0, self.noise, (len(f), 3))
        )
        obs = (q.copy(), att, a)
        self.raw.append((self.mode, target, *obs))
        # rollout can leave derived quantities at the last integration stage.
        d.qpos[:] = self.state[1 : 1 + m.nq]
        d.qvel[:] = self.state[1 + m.nq : 1 + m.nq + m.nv]
        mj.mj_forward(m, d)
        point = d.body("load").xpos.copy() if self.mode else np.zeros(3)
        offset = (
            self.frame.T @ (point - self.origin) - self.offset
            if self.mode == 2
            else np.zeros(3)
        )
        if self.flex and self.mode == 2:
            self.shift.append(
                self.frame.T @ d.joint("flex").xaxis * d.qpos[self.flexidx]
            )
        else:
            self.shift.append(np.zeros(3))
        if self.mode:
            # Audit the peak payload excursion every 20 ms, never sent to policy.
            sample = []
            for row in x[0, 9::10]:
                d.qpos[:] = row[1 : 1 + m.nq]
                mj.mj_kinematics(m, d)
                sample.append(d.body("load").xpos.copy())
            prev = (
                self.truth[-1][-1]
                if self.truth and self.raw[-2][0] == self.mode
                else self.origin + self.frame @ self.p
            )
            self.route += float(
                np.linalg.norm(
                    np.diff(np.vstack([prev, *sample]), axis=0), axis=1
                ).sum()
            )
            self.peak = max(
                self.peak,
                float(
                    np.linalg.norm(
                        np.array(sample) - self.origin - self.frame @ self.p, axis=1
                    ).max()
                ),
            )
        self.truth.append(
            (self.state[1:4] - first[1:4], q - target, offset, d.qvel.copy(), point)
        )
        return obs
