"""The passive yaw hinge has neither actuator nor damping. All DOFs are integrated."""

from copy import copy, deepcopy

import mujoco as mj
import numpy as np

from spindle.rig import Machine

from .motion import HZ


class Bearing(Machine):
    def __init__(
        self, seed, family="random", noise=1e-5, steps=4, drag=0.0, shock=False
    ):
        super().__init__(seed, family, noise)
        r = np.random.default_rng(seed + 18223)
        self.target = r.uniform(0.32, 0.61) * r.choice([-1.0, 1.0])
        self.delay = r.integers(0, 8, size=self.n)
        self.buffer = np.zeros((max(self.delay) + 1, self.n))
        self.steps = steps
        self.port = np.arange(self.n)
        self.ground = np.linalg.inv(self.drive)
        self.spring = np.r_[0.0, r.uniform(1900, 4200, self.n)]
        damp = np.r_[drag, r.uniform(68, 124, self.n)]
        for m, _ in self.devices:
            m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
            m.opt.timestep = 1.0 / (HZ * steps)
            m.dof_damping[:] = damp
            m.jnt_stiffness[:] = self.spring
        self.drag = drag
        self.shock = shock
        self.loaded = False
        self.at = int(r.integers(int(4.7 * HZ), int(6.7 * HZ)))
        self.dock = None

    def move(self, commands):
        if (
            commands.shape[1] != self.n
            or not np.isfinite(commands).all()
            or abs(commands).max() > 1.0
        ):
            raise ValueError("motor limits")
        states = np.empty((len(commands), self.n + 1))
        for t, x in enumerate(commands):
            if self.tick == self.at:
                self.latch()
            m, d = self.devices[self.loaded]
            self.buffer[self.tick % len(self.buffer)] = x
            u = self.buffer[(self.tick - self.delay) % len(self.buffer), self.port]
            d.qfrc_applied[:] = self.spring * (self.drive[:, 1:] @ u)
            mj.mj_step(m, d, nstep=self.steps)
            states[t] = d.qpos
            self.tick += 1
        true = states @ self.ground.T
        seen = true + self.noise.normal(0.0, self.sigma, true.shape)
        self.record.append((commands.copy(), seen.copy(), true))
        return seen

    def latch(self):
        if self.loaded:
            raise ValueError("one pickup")
        a, old = self.devices[0]
        b, new = self.devices[1]
        new.qpos[:] = old.qpos
        # An initially stationary mass welds to the moving tip. Generalized
        # momenta are continuous, velocities need not be.
        before = np.empty((a.nv, a.nv))
        after = np.empty_like(before)
        for m, d, M in [(a, old, before), (b, new, after)]:
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, M)
        if self.shock:
            impulse = np.zeros(a.nv)
            impulse[1 + self.seed % self.n] = 0.45
            old.qvel[:] += np.linalg.solve(before, impulse)
            return
        new.qvel[:] = np.linalg.solve(after, before @ old.qvel)
        self.loaded = True
        self.dock = new.qpos @ self.ground.T
        self.jump = (new.qvel - old.qvel) @ self.ground.T

    def heading(self, cmd):
        return float(self.move(cmd)[-1, 0])

    def fork(self):

        other = copy(self)
        other.devices = [(m, copy(d)) for m, d in self.devices]
        other.buffer = self.buffer.copy()
        other.record = []
        other.noise = deepcopy(self.noise)
        return other

    def momentum_residual(self):
        m, d = self.devices[self.loaded]
        mj.mj_forward(m, d)
        mass = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, d, mass)
        return float(mass[0] @ d.qvel + self.drag * d.qpos[0])
