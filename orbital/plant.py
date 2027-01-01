"""Evaluator only. A hidden 3D carriage with an independent force schedule."""

from xml.etree import ElementTree as E

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from recoil.plant import rot, vec
from skate.plant import Plane


class Carriage(Plane):
    def __init__(self, seed, group):
        super().__init__(
            seed, serial=group != "tree", slide=True, encoder_sd=1e-6, noise=0.006
        )
        self.group = group
        rng = np.random.default_rng(seed + 24419)
        xml = E.fromstring(self.loaded_xml)
        part = xml.find('.//body[@name="load"]')
        part.remove(part.find("joint"))
        self.K = rng.uniform(750, 2200, 3)
        self.C = rng.uniform(78, 136, 3)
        if group == "loose":
            self.K[:] = 0.0
            self.C[:] = 0.0
        self.directions = Rotation.random(random_state=rng).as_matrix()
        for i, direction in enumerate(self.directions):
            E.SubElement(
                part,
                "joint",
                type="slide",
                name=("flex", "cross", "depth")[i],
                axis=vec(direction),
                stiffness=str(self.K[i]),
                damping=str(self.C[i]),
            )
        self.system = mj.MjModel.from_xml_string(E.tostring(xml, encoding="unicode"))
        t = np.arange(16000)
        self.reference = np.zeros((len(t), 3))
        self.onsets = []
        for lo, hi in [(40, 510), (710, 965)]:
            for _ in range(rng.integers(3, 8)):
                start = int(rng.integers(lo, hi))
                self.onsets.append(start)
                dt = int(rng.integers(1, 97))
                u = rng.normal(size=3)
                u *= rng.uniform(0.004, 0.014) / np.linalg.norm(u)
                z = np.clip((t - start + 1) / dt, 0, 1)
                self.reference += (z * z * (3 - 2 * z))[:, None] * u
        if group == "loose":
            # No spring or damper. A random internal thrust history.
            switches = np.cumsum(rng.integers(6, 50, 45))
            self.force = rng.normal(0, 0.85, (46, 3))[np.searchsorted(switches, t)]
            self.onsets = list(switches)
        else:
            self.force = self.reference * self.K
        self.positions = []
        self.slides = []

    def attach(self):
        self.pickup()
        a = self.flexidx
        m = self.system
        self.state = np.insert(self.state, 1 + a, [0.0, 0.0])
        b = m.joint("flex").dofadr[0]
        self.state = np.insert(self.state, 1 + m.nq + b, [0.0, 0.0])
        self.idx = np.array([m.joint(f"p{i}").qposadr[0] for i in range(self.n)])
        self.modes[2] = (m, mj.MjData(m))

    def act(self, u):
        if self.mode == 0:
            return self.play(u)
        m, d = self.modes[2]
        assert u.ndim == 2 and u.shape[1] == self.n and np.max(abs(u)) <= 0.85
        stimulus = np.zeros((len(u), m.nv))
        i = m.joint("flex").dofadr[0]
        j = self.clock - self.launch
        stimulus[:, i : i + 3] = self.force[j : j + len(u)]
        x, s = rollout(
            m,
            d,
            self.state,
            np.column_stack((u, stimulus)),
            control_spec=int(mj.mjtState.mjSTATE_CTRL)
            | int(mj.mjtState.mjSTATE_QFRC_APPLIED),
        )
        states = np.vstack((self.state, x[0]))
        self.state = states[-1].copy()
        self.command = u[-1].copy()
        q = states[:-1, 1 + self.idx]
        v = 1 + m.nq
        dv = np.diff(states[:, v : v + 3], axis=0)
        att = s[0]
        a = (
            np.einsum("tji,tj->ti", rot(att), dv) / 0.002
            + self.bias
            + self.sensor.normal(0, self.noise, (len(u), 3))
        )
        obs = (q + self.sensor.normal(0, self.encoder_sd, q.shape), att, a)
        self.log.append((2, u, *obs))
        self.clock += len(u)
        out = []
        for row in states[:-1]:
            d.qpos[:] = row[1 : 1 + m.nq]
            mj.mj_kinematics(m, d)
            out.append(d.body("load").xpos.copy())
        self.positions.append((np.array(out) - self.origin) @ self.frame - self.initial)
        self.slides.append(
            states[:-1, 1 + self.flexidx : 4 + self.flexidx] @ self.directions
        )
        return obs
