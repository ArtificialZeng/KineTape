"""Evaluator-only hidden motor ripple. The same force law holds before and after pickup."""

import numpy as np

from odometer.rig import Transmission
from tare.blind import HiddenServo


class Ripple:
    def setup(self, seed, mag):
        r = np.random.default_rng(seed + 91031)
        self.amplitude = r.uniform(0.5, 1.0, self.r.n) * mag
        self.frequency = r.uniform(115, 220, self.r.n)
        self.phase = r.uniform(-np.pi, np.pi, self.r.n)

    def step(self, ref):
        load = self.P.T @ (
            self.amplitude
            * np.sin(self.frequency * (self.P @ self.drive.q) + self.phase)
        )
        result = super().step(ref - load / self.kp)
        self.commands[-1] = ref.copy()
        return result


class Machine(Ripple, HiddenServo):
    def __init__(self, seed, axes, mode, mag, mixed=False):
        super().__init__(seed, axes, mode)
        self.setup(seed, mag)
        self.P = np.eye(self.r.n)
        if mixed:
            self.P = np.linalg.qr(
                np.random.default_rng(seed + 390113).normal(size=self.P.shape)
            )[0]

    def fork(self):
        base = super().fork()
        out = Machine.__new__(Machine)
        out.__dict__.update(base.__dict__)
        return out


class Loaded(Ripple, Transmission):
    pass


def fork(sim, g):
    run = Loaded.__new__(Loaded)
    run.__dict__.update(sim.fork().__dict__)
    return run.install(g)
