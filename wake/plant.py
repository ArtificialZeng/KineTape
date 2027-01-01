"""Four worlds, one empty observation history and two incompatible sensors."""

import numpy as np

from cove.identify import reroot
from moor.rig import Drifter, shape
from sounding.plant import Robot
from spindle.policy import ancestry


class Quartet(Robot):
    def __init__(self, seed, kind, noise, layout):
        if layout == "tree":
            super().__init__(seed, "tree", noise, "any")
            return
        rng = np.random.default_rng(460011 + seed)
        light, heavy = rng.uniform(0.16, 0.22), rng.uniform(0.31, 0.40)
        theta = light if kind == "light" else heavy
        other = heavy if kind == "light" else light
        phase = np.exp(1j * rng.uniform(-np.pi, np.pi))

        def geometry(rand, n, branch, theta):
            if layout == "near":
                return shape(rand, n, False, theta)
            # The far-light world is the same empty chain as near-heavy,
            # expressed in coordinates rooted at the opposite end.
            parent, v, p, mass, home, mom, _, j = shape(rand, n, False, other)
            tip = ancestry(parent).sum(axis=1).argmax()
            new, _ = reroot(parent, tip)
            order = np.r_[parent, tip]
            return (
                new,
                -v,
                p * phase * 0.24 / theta,
                mass[order],
                home[order],
                mom[order],
                mass.sum() * theta / (1 - theta),
                j,
            )

        Drifter.__init__(
            self, seed, kind, noise * 1e-5, geometry=geometry, fraction=theta
        )
        self.goal = 0.020 * np.exp(1j * rng.uniform(-np.pi, np.pi))
        self.offset = 0.075 * complex(*rng.uniform(-1, 1, 2))
        self.site = (
            -1 if layout == "near" else int(ancestry(self.parent).sum(axis=1).argmax())
        )
        self.support = (
            np.zeros(self.n)
            if self.site < 0
            else ancestry(self.parent)[self.site].astype(float)
        )
        self.bias = 0.3 * complex(*rng.normal(size=2))
        self.acc_sd = 0.12 * np.sqrt(noise)
        self.acc_rng = np.random.default_rng(seed + 847713)
        self.queries = 0
