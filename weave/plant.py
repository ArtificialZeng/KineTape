"""Hidden dynamics and sampled proprioception, with continuous joint encoders."""

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout

from recoil.plant import Rig, rot


class Stream(Rig):
    def __init__(self, *args, encoder_sd=0.0, **kwargs):
        super().__init__(*args, **kwargs)
        self.encoder_sd = encoder_sd
        self.log = []
        self.trip = []
        self.clock = 0

    def play(self, u):
        m, d = self.modes[self.mode]
        assert u.ndim == 2 and u.shape[1] == self.n and np.max(abs(u)) <= 0.85
        if (
            self.mode
            and self.flex
            and self.onset is not None
            and self.clock - self.launch
            <= self.onset
            < self.clock - self.launch + len(u)
        ):
            at = self.onset - (self.clock - self.launch)
            a, b = rollout(m, d, self.state, u[:at])
            m.qpos_spring[self.flexidx] = self.amount
            c, e = rollout(m, d, a[0, -1], u[at:])
            x, s = np.concatenate((a, c), 1), np.concatenate((b, e), 1)
        else:
            x, s = rollout(m, d, self.state, u)
        last = self.state
        self.state = x[0, -1].copy()
        self.command = u[-1].copy()
        states = np.vstack((last, x[0]))
        q = states[:-1, 1 + self.idx]
        v = 1 + m.nq
        dv = np.diff(states[:, v : v + 3], axis=0)
        att = s[0]
        a = (
            np.einsum("tji,tj->ti", rot(att), dv) / 0.002
            + self.bias
            + self.sensor.normal(0, self.noise, (len(u), 3))
        )
        obs = (q + self.sensor.normal(0, self.encoder_sd, q.shape), att, a)
        self.log.append((self.mode, u, *obs))
        self.clock += len(u)
        if self.mode:
            sample = []
            for row in states[::5]:
                d.qpos[:] = row[1 : 1 + m.nq]
                mj.mj_kinematics(m, d)
                sample.append(d.body("load").xpos.copy())
            self.truth.append((None, None, None, None, sample[-1]))
            self.trip.append(
                (self.mode, self.frame.T @ (np.array(sample) - self.origin).T)
            )
        return obs

    def pickup(self, onset=None, amount=0.009):
        """Add the hidden mount directly. The root load model never runs."""
        assert self.mode == 0 and not np.any(self.command)
        self.mode = 2
        m, d = self.modes[2]
        if self.flex:
            self.flexidx = m.joint("flex").qposadr[0]
            self.state = np.insert(self.state, 1 + self.flexidx, 0.0)
            self.state = np.insert(
                self.state, 1 + m.nq + m.joint("flex").dofadr[0], 0.0
            )
        self.idx = np.array([m.joint(f"p{i}").qposadr[0] for i in range(self.n)])
        self.origin = self.state[1:4].copy()
        self.frame = rot(self.state[4:8])
        self.launch = self.clock
        self.onset = onset
        self.amount = amount
        self.speed = np.linalg.norm(self.state[1 + m.nq : 1 + m.nq + m.nv])
        self.home = np.linalg.norm(self.state[1 + self.idx])
        d.qpos[:] = self.state[1 : 1 + m.nq]
        mj.mj_kinematics(m, d)
        self.initial = self.frame.T @ (d.body("load").xpos - self.origin)
        self.direction = self.frame.T @ d.joint("flex").xaxis if self.flex else None
