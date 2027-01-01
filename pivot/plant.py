"""A moment-free support at an unreported point of the sensor body."""

from xml.etree import ElementTree as E

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout

from recoil.plant import vec
from weave.plant import Stream, rot


class Dock(Stream):
    def __init__(self, seed, **kw):
        super().__init__(seed, **kw)
        self.point = np.random.default_rng(seed + 63921).normal(0, 0.105, 3)

    def dock(self, u):
        assert len(self.log) == 0
        xml = E.fromstring(self.empty_xml)
        base = xml.find("./worldbody/body")
        base.remove(base.find("freejoint"))
        E.SubElement(base, "joint", type="ball", pos=vec(self.point))
        m = mj.MjModel.from_xml_string(E.tostring(xml, encoding="unicode"))
        d = mj.MjData(m)
        first = np.r_[0.0, d.qpos, d.qvel, d.act]
        x, s = rollout(m, d, first, u)
        states = np.vstack((first, x[0]))
        q = states[:-1, self.idx - 2]
        R = rot(states[:, 1:5])
        v = 1 + m.nq
        velocity = -np.einsum(
            "tij,tj->ti", R, np.cross(states[:, v : v + 3], self.point)
        )
        acc = np.einsum("tji,tj->ti", R[:-1], np.diff(velocity, axis=0)) / 0.002
        obs = (
            q + self.sensor.normal(0, self.encoder_sd, q.shape),
            s[0],
            acc + self.bias + self.sensor.normal(0, self.noise, acc.shape),
        )
        self.log.append((-1, u, *obs))
        row = states[-1]
        self.state = np.r_[
            row[0], self.point - R[-1] @ self.point, row[1:v], velocity[-1], row[v:]
        ]
        self.drift = np.linalg.norm(self.state[1 + m.nq + 3 : 1 + m.nq + 3 + m.nv + 3])
        self.clock += len(u)
        return obs


class Sibling(Dock):
    """Instrument an exact counterexample with the same observation interface."""

    def __init__(self, seed, n, scale, member, noise=0.001, encoder_sd=1.0e-6):
        from .twins import family, make

        shared, *bodies = family(seed, n, scale)
        body = bodies[member]
        self.factor = body[-1]
        self.theta = body[1]
        self.point = shared[-1]
        self.n = n
        self.parent = np.full(n, -1)
        order = np.random.default_rng(seed + 912904).permutation(n)
        self.parent[order[1:]] = order[:-1]
        self.holder = order[-1]
        self.axes = shared[1][1:][np.argsort(order)]
        self.p = body[2].sum(0)
        self.modes = []
        for kind in ("empty", "loaded"):
            xml = E.fromstring(make(shared, body, kind))
            xml.find("./option").set("timestep", ".002")
            base = xml.find("./worldbody/body")
            E.SubElement(base, "site", name="imu")
            E.SubElement(
                E.SubElement(xml, "sensor"), "framequat", objtype="site", objname="imu"
            )
            for j, port in zip(xml.iter("joint"), order):
                j.set("name", f"p{port}")
            if kind == "loaded":
                xml.find('.//body[@name="cargo"]').set("name", "load")
                xml.find('.//joint[@type="slide"]').set("name", "flex")
            servo = E.SubElement(xml, "actuator")
            for i in range(n):
                E.SubElement(
                    servo,
                    "position",
                    joint=f"p{i}",
                    kp="1400",
                    kv="58",
                    timeconst=".031",
                )
            s = E.tostring(xml, encoding="unicode")
            if kind == "empty":
                self.empty_xml = s
            m = mj.MjModel.from_xml_string(s)
            self.modes.append((m, mj.MjData(m)))
        self.modes.insert(1, None)
        m, d = self.modes[0]
        self.idx = np.array([m.joint(f"p{i}").qposadr[0] for i in range(n)])
        self.state = np.r_[0.0, d.qpos, d.qvel, d.act]
        self.sensor = np.random.default_rng(seed + 873943)
        self.bias = self.sensor.normal(0, 0.13, 3)
        self.noise = noise
        self.encoder_sd = encoder_sd
        self.mode = self.clock = 0
        self.flex = True
        self.log, self.trip, self.truth = [], [], []
        self.command = np.zeros(n)
        self.goal = np.random.default_rng(seed + 571980).normal(size=3)
        self.goal *= 0.020 / np.linalg.norm(self.goal)

    def pickup(self, onset=None, amount=0.009):
        super().pickup(onset, amount * self.factor)
