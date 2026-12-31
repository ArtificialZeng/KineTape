"""Evaluator. Extend the tray task with fully actuated, visually hidden limbs."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from glide.drive import LIMIT, METER
from tray.plant import Table, vec


class Grove(Table):
    def add_limbs(self, world, model, seed):
        rng = np.random.default_rng(5749 * seed)
        # Original moving bodies remain first in depth-first joint order.
        arm = [
            world.find(f".//body[@name='{model.body(i).name}']") for i in self.bodies
        ]
        extra = []
        for j in range(int(rng.integers(3, 7))):
            if j == 0:
                parent = arm[rng.integers(0, 2)]
            elif j == 1:
                parent = extra[0]
            elif j == 2:
                parent = arm[rng.integers(len(arm) - 2, len(arm))]
            else:
                pool = [world, *arm, *extra, *extra]
                parent = pool[rng.integers(len(pool))]
            node = ET.SubElement(
                parent, "body", name=f"twig{j}", pos=vec(rng.uniform(-0.19, 0.19, 3))
            )
            ET.SubElement(
                node,
                "joint",
                type="hinge",
                axis=vec(rng.normal(size=3)),
                limited="false",
                armature=".105",
                damping="2.5",
                stiffness="2",
                frictionloss="0",
            )
            ET.SubElement(
                node,
                "inertial",
                pos=vec(rng.uniform(-0.15, 0.15, 3)),
                mass=str(rng.uniform(0.28, 1.1)),
                diaginertia=".004 .006 .007",
            )
            extra.append(node)
        self.spine = self.n
        return len(extra)

    def remap(self, m, M, seed):
        self.n = n = M.nv - 6
        self.home = np.r_[self.home, np.zeros(n - self.spine)]
        assert [M.body(i).name for i in M.jnt_bodyid[: self.spine]] == [
            m.body(i).name for i in self.bodies
        ]
        rng = np.random.default_rng(seed * 5843)
        self.order = rng.permutation(n)
        self.port = np.argsort(self.order)
        self.gain = rng.uniform(0.75, 1.08, n) * rng.choice([-1.0, 1.0], n)
        self.positions = [np.zeros(n)]
        labels = {j: self.port[i] for i, j in enumerate(M.jnt_bodyid[:n])}
        self.parents = np.full(n, -1)
        for k, j in enumerate(M.jnt_bodyid[:n]):
            i = M.body_parentid[j]
            while i and i not in labels:
                i = M.body_parentid[i]
            self.parents[self.port[k]] = labels.get(i, -1)
        self.peak = 0.0

    def driven(self, q, v, a, t):
        # Ideal position drive before the handover. Inverse dynamics implements
        # the effort transducer. No mass matrix or state derivatives are returned.
        m, d = self.m, self.d
        d.qpos[self.order] = self.home[self.order] + self.gain * q
        d.qvel[self.order] = self.gain * v
        d.qacc[self.order] = self.gain * a
        d.time = t
        mj.mj_inverse(m, d)
        u = d.qfrc_inverse[self.order] * self.gain
        self.peak = max(self.peak, float(abs(u).max()))
        if self.peak > LIMIT or d.nefc:
            raise ValueError("drive limit or contact")
        return u + self.port_rng.uniform(-METER, METER, self.n), self.view()

    def view(self):
        return self.d.xpos[self.plate] + self.sensor.uniform(-5e-5, 5e-5, 3)
