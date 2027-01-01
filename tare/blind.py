"""Evaluator for the two-channel experiment. Controller has no torque or gain access."""

import numpy as np

from .world import Stream


class HiddenServo(Stream):
    def __init__(self, seed, axes, mode):
        super().__init__(seed, axes, mode)
        rng = np.random.default_rng(seed + 87202)
        self.kp = rng.uniform(2750.0, 6200.0, self.r.n)
        self.kd = rng.uniform(42.0, 77.0, self.r.n)

    def step(self, ref):
        return super().step(ref, self.kp, self.kd)

    def read(self, ref):
        return self.observe(ref)[:, :2].copy()

    def fork(self):
        d = super().fork()
        out = HiddenServo.__new__(HiddenServo)
        out.__dict__.update(d.__dict__)
        return out
