"""Evaluator. One intact auxiliary mass can board before the unannounced target."""

from copy import copy

import mujoco as mj
import numpy as np

from wake.plant import Quartet


class Station(Quartet):
    def __init__(self, seed, kind, noise, layout, kg):
        super().__init__(seed, kind, noise, layout)
        self.target = self.devices[1]
        rng = np.random.default_rng(seed + 839114)
        rng.random()  # Keep exactly the auxiliary inertia in the earlier experiment.
        spin = rng.uniform(0.001, 0.004) * np.array([0.7, 0.75, 1.0])

        def pair(combined):
            b = copy(self.target[0])
            s = b.body("load")
            s.mass[0] = kg + combined * self.load
            s.inertia[:] = spin + combined * s.inertia
            d = mj.MjData(b)
            mj.mj_setConst(b, d)
            np.testing.assert_allclose(
                b.body_subtreemass[0], self.mass.sum() + s.mass[0]
            )
            return b, d

        self.helper = pair(False)
        self.both = pair(True)
        self.events = []

    def exchange(self, add):
        if add:
            assert not self.loaded and not self.events and self.tick < self.at
            self.devices[1] = self.helper
            self.latch()
            self.loaded = False
            self.devices = [self.helper, self.both]
        else:
            assert (
                self.loaded and len(self.events) == 1 and self.devices[1] is self.both
            )
            old = self.both[1]
            _, d = self.target
            d.qpos[:] = old.qpos
            d.qvel[:] = old.qvel
            d.time = old.time
            self.devices[1] = self.target
        m, d = self.devices[self.loaded]
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        self.events.append(
            [
                self.tick - 1,
                float(np.linalg.norm(d.subtree_linvel[0])),
                float(abs(d.subtree_angmom[0, 2])),
            ]
        )
