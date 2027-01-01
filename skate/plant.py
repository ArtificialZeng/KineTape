"""One optional frictionless planar guide on the base. No force or pose readout."""

from xml.etree import ElementTree as E

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from pivot.plant import Dock
from recoil.plant import rot, vec


class Plane(Dock):
    def __init__(self, seed, **kw):
        super().__init__(seed, **kw)
        rng = np.random.default_rng(seed + 64128)
        self.point = rng.normal(0, 0.106, 3)
        self.frame_axes = Rotation.random(random_state=rng).as_matrix()
        self.normal = self.frame_axes[2]

    def guide(self, u):
        assert self.mode == 0 and self.log and not np.any(self.command)
        xml = E.fromstring(self.empty_xml)
        base = xml.find("./worldbody/body")
        base.remove(base.find("freejoint"))
        # The free slides move the ball joint in two tangent directions.
        for tangent in self.frame_axes[:2]:
            E.SubElement(base, "joint", type="slide", axis=vec(tangent))
        E.SubElement(base, "joint", type="ball", pos=vec(self.point))
        m = mj.MjModel.from_xml_string(E.tostring(xml, encoding="unicode"))
        d = mj.MjData(m)
        v = 1 + m.nq
        z = self.state
        T = rot(z[4:8])
        w = z[v + 4 : v + 7]
        vel = T.T @ z[v + 1 : v + 4] + np.cross(w, self.point)
        self.latch_speed = float(vel @ self.normal)
        first = np.r_[
            z[0],
            np.zeros(2),
            1.0,
            0.0,
            0.0,
            0.0,
            z[8 : v + 1],
            self.frame_axes[:2] @ vel,
            z[v + 4 :],
        ]
        x, s = rollout(m, d, first, u)
        a = np.vstack([first, x[0]])
        R = rot(a[:, 3:7])
        q = a[:-1, self.idx]
        omega = a[:, v + 2 : v + 5]
        velocity = a[:, v : v + 2] @ self.frame_axes[:2] - np.einsum(
            "tij,tj->ti", R, np.cross(omega, self.point)
        )
        acc = np.einsum("tji,tj->ti", R[:-1], np.diff(velocity, axis=0)) / 0.002
        att = Rotation.from_matrix(T @ rot(s[0])).as_quat(scalar_first=True)
        obs = (
            q + self.sensor.normal(0, self.encoder_sd, q.shape),
            att,
            acc + self.bias + self.sensor.normal(0, self.noise, acc.shape),
        )
        self.log.append((-1, u, *obs))
        row = a[-1]
        p = z[1:4] + T @ (
            row[1:3] @ self.frame_axes[:2] + self.point - R[-1] @ self.point
        )
        quat = Rotation.from_matrix(T @ R[-1]).as_quat(scalar_first=True)
        self.state = np.r_[row[0], p, quat, row[7:v], T @ velocity[-1], row[v + 2 :]]
        self.clock += len(u)
        self.command = u[-1].copy()
        self.omega = omega[-1]
        self.normal_end = R[-1].T @ self.normal
        return obs


class Testbed(Plane):
    """Control a side branch's leverage without changing the port count."""

    def __init__(self, seed, group):
        super().__init__(
            seed, serial=group != "random", slide=True, encoder_sd=1.0e-6, noise=0.006
        )
        rng = np.random.default_rng(seed + 89213)
        self.lever = None
        self.readout = seed + 812930
        if group == "fork":
            first = int(np.flatnonzero(self.parent < 0)[0])
            second = int(np.flatnonzero(self.parent == first)[0])
            self.parent[second] = -1
            self.lever = 10 ** rng.uniform(-2.8, -0.40)
            self.fork(first, second)
        m, _d = self.modes[2]
        self.stiff = rng.uniform(740, 1800)
        self.damp = rng.uniform(63, 144)
        m.joint("flex").stiffness[0] = self.stiff
        m.joint("flex").damping[0] = self.damp
        self.at = int(rng.integers(60, 220))
        self.shift = rng.uniform(0.006, 0.014)
        self.lag = int(rng.integers(35, 438))
        self.jump = (
            0.0
            if group == "steady"
            else rng.choice([-1.0, 1.0]) * rng.uniform(0.004, 0.013)
        )
        self.second = None

    def fork(self, first, second):
        for mode, xml in ((0, self.empty_xml), (2, self.loaded_xml)):
            root = E.fromstring(xml)
            base = root.find("./worldbody/body")
            leaf = base.find(f'./body[@name="part{first}"]')
            chain = leaf.find(f'./body[@name="part{second}"]')
            d = self.modes[mode][1]
            link = d.body(f"part{second}")
            chain.set("pos", vec(link.xpos))
            chain.set("quat", vec(link.xquat))
            leaf.remove(chain)
            base.append(chain)
            cm = leaf.find("inertial")
            axis = np.fromstring(leaf.find("joint").get("axis"), sep=" ")
            z = np.fromstring(cm.get("pos"), sep=" ")
            arm = z - axis * (z @ axis)
            cm.set("pos", vec(arm * self.lever / np.linalg.norm(arm)))
            xml = E.tostring(root, encoding="unicode")
            if mode == 0:
                self.empty_xml = xml
            else:
                self.loaded_xml = xml
            m = mj.MjModel.from_xml_string(xml)
            d = mj.MjData(m)
            mj.mj_forward(m, d)
            self.modes[mode] = m, d

    def act(self, u):
        if self.mode == 2 and self.second is None and len(u) == 455:
            # Schedule relative to first correction. No event information
            # is supplied to the controller.
            self.second = self.clock - self.launch + self.lag
            self.onset = self.second
            self.amount = self.shift + self.jump
        return self.play(u)

    def attach(self):
        self.pickup(self.at, self.shift)
        self.sensor = np.random.default_rng(self.readout)
