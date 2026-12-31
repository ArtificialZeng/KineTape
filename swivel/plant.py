"""Evaluator only. One selectable friction surface, concentric drives."""

import copy
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ripple.bench import Plant


def heading(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


class Bearing(Plant):
    def __init__(self, root, i, seed, select=None):
        self.select = select
        super().__init__(root, i, seed)
        self.m.opt.impratio = 20.0
        rng = np.random.default_rng(8177 * seed)
        phi = rng.uniform(-np.pi, np.pi)
        self.offset_xy = rng.uniform(0.06, 0.095) * np.array([np.cos(phi), np.sin(phi)])
        self.angle = rng.choice([-1.0, 1.0]) * rng.uniform(0.38, 0.62)
        self.wheel = self.port[self.spine + self.select]
        self.socket = self.m.body(
            "tray" if self.select == 0 else f"rotor{self.select}"
        ).id
        self.flange = self.m.body_parentid[self.socket]
        self.indexing = False
        self.log = []

    def add_limbs(self, world, model, seed):
        self.spine = self.n
        rng = np.random.default_rng(7789 * seed)
        count = int(rng.integers(3, 7))
        chosen = int(rng.integers(count))
        if self.select is None:
            self.select = chosen
        if self.select not in range(count):
            raise ValueError("bad contact selection")
        tip = world.find(f".//body[@name='{model.body(self.bodies[-1]).name}']")
        tray = tip.find("body[@name='tray']")
        template = copy.deepcopy(tray)
        for j in range(count):
            item = tray if not j else copy.deepcopy(template)
            if j:
                item.set("name", f"rotor{j}")
                tip.append(item)
            geom = item.find("geom")
            geom.set("name", f"surface{j}")
            geom.set("contype", str(int(j == self.select)))
            geom.set("conaffinity", str(int(j == self.select)))
            geom.set("friction", ".85 .001 .0001")
            ET.SubElement(
                item,
                "joint",
                type="hinge",
                axis="0 0 1",
                limited="false",
                armature=".105",
                damping="2.5",
                stiffness="0",
                frictionloss="0",
            )
            ET.SubElement(
                item,
                "inertial",
                pos="0 0 -.005",
                mass=".11",
                diaginertia=".0013 .0013 .0025",
            )
        return count

    def pose_readout(self):
        mj.mj_kinematics(self.m, self.d)
        R = self.d.xmat[self.flange].reshape(3, 3) @ self.mount.T
        B = self.d.xmat[self.block].reshape(3, 3)
        rel = R.T @ (self.d.xpos[self.block] - self.d.xpos[self.socket])
        return np.r_[
            self.d.xpos[self.socket], rel, heading(R.T @ B), self.qv()[0][self.wheel]
        ]

    def start_readout(self):
        self.mount = self.d.xmat[self.flange].reshape(3, 3).copy()
        self.initial = self.pose_readout()
        self.indexing = True
        self.log = [self.initial]

    def step(self, u):
        super().step(u)
        if self.indexing:
            self.log.append(self.pose_readout())
