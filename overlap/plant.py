"""Evaluator. Two unknown loads at different points on one link. Continuous free flight."""

from copy import copy, deepcopy

import mujoco as mj
import numpy as np

from wake.plant import Quartet


class Exchange(Quartet):
    def __init__(self, seed, kind, noise, layout, regime="sealed"):
        super().__init__(seed, kind, noise, layout)
        rng = np.random.default_rng(seed + 609221)
        self.first_theta = self.theta * rng.uniform(0.82, 1.08)
        self.first_mass = self.mass.sum() * self.first_theta / (1 - self.first_theta)
        self.first_p = self.p * (
            1 + rng.uniform(0.22, 0.58) * np.exp(1j * rng.uniform(-np.pi, np.pi))
        )
        if regime == "aligned":
            self.first_p = self.p
        self.first_spin = rng.uniform(0.0015, 0.006)
        self.empty, self.second = self.devices
        self.first = self.stage(self.first_mass, self.first_p, self.first_spin)
        self.spin = self.second[0].body("load").inertia[2]
        incoming = self.load
        if regime == "drain":
            incoming *= rng.uniform(1.38, 2.0)
        if regime == "aligned":
            joint = self.theta * 1.92
            incoming = self.mass.sum() * joint / (1 - joint) - self.first_mass
        self.incoming = incoming
        self.retained = self.load / incoming
        assert 0.0 < self.retained <= 1.0
        total = self.first_mass + incoming
        home = (self.first_mass * self.first_p + incoming * self.p) / total
        combined = (
            self.first_spin
            + self.spin
            + self.first_mass * incoming / total * abs(self.p - self.first_p) ** 2
        )
        self.both = self.stage(total, home, combined)
        self.devices = [self.empty, self.first]
        self.drift = []

    def stage(self, mass, p, spin):
        m = copy(self.second[0])
        s = m.body("load")
        s.mass[0] = mass
        s.inertia[:] = spin * np.array([0.7, 0.75, 1.0])
        s.pos[:2] = [p.real, p.imag]
        d = mj.MjData(m)
        mj.mj_setConst(m, d)
        return m, d

    def fork(self):
        if self.devices[1][0] is not self.first[0] or not self.loaded:
            raise ValueError("fork before handover")
        m = copy(self)
        m.record = self.record.copy()
        m.noise = deepcopy(self.noise)
        m.buffer = self.buffer.copy()
        m.drift = []
        for name in ("empty", "first", "second", "both"):
            a, d = getattr(self, name)
            setattr(m, name, (a, copy(d)))
        m.devices = [m.empty, m.first]
        return m

    def exchange(self, add):
        """A arrives automatically. Add stationary B, or let A go with its current velocity."""
        a, d = self.devices[int(self.loaded)]
        old = a.body("load").mass[0] if self.loaded else 0
        assert self.tick > self.at
        if add:
            assert a is self.first[0] or not self.loaded
            self.grasp = self.tick - 1
            self.pickup = d.qpos.copy()
            self.b_start = complex(*d.qpos[:2]) + self.p * np.exp(1j * d.qpos[2])
            device = self.both if self.loaded else self.second
        else:
            assert self.loaded and a in (self.both[0], self.first[0])
            self.release = self.tick - 1
            device = self.second if a is self.both[0] else self.empty
        b, e = device
        e.qpos[:] = d.qpos
        e.time = d.time
        mj.mj_forward(a, d)
        mj.mj_forward(b, e)
        if add:
            before, after = np.empty((a.nv, a.nv)), np.empty((b.nv, b.nv))
            mj.mj_fullM(a, d, before)
            mj.mj_fullM(b, e, after)
            e.qvel[:] = np.linalg.solve(after, before @ d.qvel)
        else:
            e.qvel[:] = d.qvel
        mj.mj_forward(b, e)
        mj.mj_subtreeVel(b, e)
        self.drift.append(
            [
                float(np.linalg.norm(e.subtree_linvel[0])),
                float(abs(e.subtree_angmom[0, 2])),
            ]
        )
        self.loaded = device is not self.empty
        self.devices[int(self.loaded)] = device
        net = (
            (self.incoming if device is self.both else self.load)
            if add
            else -self.first_mass
            - (self.incoming - self.load if device is self.second else 0)
        )
        assert abs(b.body_subtreemass[0] - self.mass.sum() - old - net) < 1e-8
