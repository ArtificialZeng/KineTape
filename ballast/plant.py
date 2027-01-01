"""Matched free flyers. A station presents identical fresh slugs at rest."""

from copy import copy

import mujoco as mj
import numpy as np

from wake.plant import Quartet


class Carrier(Quartet):
    def __init__(self, seed, kind, noise, layout):
        super().__init__(seed, kind, noise, layout)
        rng = np.random.default_rng(seed + 839114)
        self.ratio = rng.uniform(1.91, 2.22)
        total = self.ratio * self.theta
        self.normal = self.devices[1]
        b = copy(self.normal[0])
        s = b.body("load")
        s.mass[0] = self.mass.sum() * total / (1 - total)
        self.extra = s.mass[0] - self.load
        s.inertia[:] += rng.uniform(0.001, 0.004) * np.array([0.7, 0.75, 1.0])
        e = mj.MjData(b)
        mj.mj_setConst(b, e)
        self.combined = b, e
        self.switches = []

    def toggle(self, add):
        a, d = self.devices[1]
        assert self.loaded and (a is self.normal[0]) == add
        b, e = self.combined if add else self.normal
        e.qpos[:] = d.qpos
        e.time = d.time
        mj.mj_forward(a, d)
        mj.mj_forward(b, e)
        if add:
            before, after = np.empty((a.nv, a.nv)), np.empty((a.nv, a.nv))
            mj.mj_fullM(a, d, before)
            mj.mj_fullM(b, e, after)
            e.qvel[:] = np.linalg.solve(after, before @ d.qvel)
        else:
            e.qvel[:] = d.qvel
        mj.mj_forward(b, e)
        mj.mj_subtreeVel(b, e)
        self.devices[1] = b, e
        self.switches.append(
            [
                self.tick - 1,
                float(np.linalg.norm(e.subtree_linvel[0])),
                float(abs(e.subtree_angmom[0, 2])),
            ]
        )
