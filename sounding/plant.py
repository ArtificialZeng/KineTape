"""Evaluator. The policy never receives world coordinates, sensor location or a model."""

import mujoco as mj
import numpy as np

from catfall.motion import HZ
from moor.rig import Drifter, shape
from spindle.policy import ancestry


def twins(rng, n, branch, theta):
    # The original chain family matches normalized actuators. Rescale lengths
    # and inverse-square masses to also match the far-link accelerometer.
    parent, v, p, m, home, mom, cargo, j = shape(rng, n, branch, theta)
    ratio = 0.24 / theta
    return (
        parent,
        v * ratio,
        p * ratio,
        m / ratio**2,
        home * ratio,
        mom,
        cargo / ratio**2,
        j,
    )


class Robot(Drifter):
    def __init__(self, seed, kind="light", noise=1.0, placement="far", range_sd=0.001):
        rng = np.random.default_rng(710343 + seed)
        frac = {"light": rng.uniform(0.16, 0.22), "heavy": rng.uniform(0.31, 0.40)}
        super().__init__(
            seed,
            kind,
            noise * 1.0e-5,
            geometry=None if kind == "tree" else twins,
            fraction=frac.get(kind),
        )
        self.goal = 0.020 * np.exp(1j * rng.uniform(-np.pi, np.pi))
        self.offset = rng.uniform(-0.075, 0.075) + 1j * rng.uniform(-0.075, 0.075)
        paths = ancestry(self.parent)
        far = int(paths.sum(1).argmax())
        others = [i for i in range(-1, self.n) if i != far]
        self.site = (
            far
            if placement == "far"
            else int(rng.choice(others))
            if placement == "side"
            else int(rng.integers(-1, self.n))
        )
        self.support = (
            np.zeros(self.n) if self.site < 0 else paths[self.site].astype(float)
        )
        self.bias = rng.normal(0, 0.3) + 1j * rng.normal(0, 0.3)
        self.acc_sd = 0.12 * np.sqrt(noise)
        self.acc_rng = np.random.default_rng(seed + 847713)
        self.range_error = range_sd * rng.normal()
        self.queries = 0

    def sensor(self, x, cargo):
        # World coordinate from integrated base motion plus the actual slide path.
        yaw = np.exp(1j * x[:, 0])
        return cargo + yaw * (self.offset - self.p + x[:, 1:] @ (self.support * self.v))

    def observe(self, commands):
        """Buffer a two-axis, triangularly averaged acceleration, in the center pose."""
        obs = self.move(commands)
        _, _, x, cargo = self.record[-1]
        position = self.sensor(x, cargo)
        if len(self.record) > 1:
            _, _, prev, old = self.record[-2]
            position = np.r_[self.sensor(prev[-2:], old[-2:]), position]
            yaw = np.r_[prev[-1, 0], x[:-1, 0]]
        else:
            yaw = x[1:-1, 0]
        a = np.diff(position, n=2) * HZ**2 * np.exp(-1j * yaw)
        z = self.acc_rng.normal(0, self.acc_sd, (len(a), 2))
        return obs, a + self.bias + z[:, 0] + 1j * z[:, 1]

    def ping(self):
        """One range between the onboard inertial package and the latch."""
        if self.queries or not self.loaded:
            raise ValueError("range unavailable")
        self.queries += 1
        model, data = self.devices[1]
        mj.mj_forward(model, data)
        idx = (
            model.jnt_bodyid[model.joint(f"j{self.site}").id]
            if self.site >= 0
            else model.body("catch").id
        )
        point = complex(*data.xpos[idx, :2]) + self.offset * np.exp(1j * data.qpos[2])
        return float(
            abs(complex(*data.body("load").xpos[:2]) - point) + self.range_error
        )
