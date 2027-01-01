"""Interventions are private to the evaluator. Commands are never overwritten in the public tape."""

import numpy as np
from scipy.spatial.transform import Rotation

from chord.plant import Machine
from weave.policy import join

from .survey import LEG


class Flight(Machine):
    def __init__(self, seed, serial, event, n=6):
        super().__init__(seed, n, serial)
        rng = np.random.default_rng(seed + 13356)
        x = rng.normal(size=(3, 3))
        self.sites = Rotation.from_rotvec(
            x / np.linalg.norm(x, axis=1, keepdims=True) * np.deg2rad(5.0)
        ).as_matrix()
        self.goal = self.sites[-1] @ self.goal
        self.early = int(rng.integers(30, 311))
        self.late = int(rng.integers(395, 522))
        self.at = self.late
        self.event = event
        self.j = int(self.dead[0])
        self.healthy = (
            self.modes[0][0].actuator_gainprm.copy(),
            self.modes[0][0].actuator_biasprm.copy(),
        )

    def set_event(self, kind, j, at):
        self.event = kind
        self.j = j
        self.dead = np.array([j])
        self.at = at

    def save(self):
        return (
            self.state.copy(),
            self.command.copy(),
            self.clock,
            self.sensor.bit_generator.state,
            len(self.log),
            self.latch if hasattr(self, "latch") else None,
        )

    def restore(self, copy):
        self.state, self.command, self.clock, rng, k, self.latch = copy
        self.sensor.bit_generator.state = rng
        self.log = self.log[:k]
        m, _ = self.modes[0]
        m.actuator_gainprm[:], m.actuator_biasprm[:] = self.healthy
        if self.event == "off" and self.clock > 3 * LEG + self.at:
            self.cut()

    def step(self, u):
        assert np.isfinite(u).all() and np.max(abs(u)) <= 0.85
        v = u.copy()
        i = 3 * LEG + self.at - self.clock
        if i >= len(v):
            return self.play(v)
        obs = []
        if i > 0:
            obs.append(self.play(v[:i]))
        if i >= 0:
            self.latch = self.command[self.j]
            if self.event == "off":
                self.cut()
        k = max(0, i)
        if self.event == "stale":
            v[k:, self.j] = self.latch
        obs.append(self.play(v[k:]))
        return join(obs)
