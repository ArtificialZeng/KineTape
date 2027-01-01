"""Continuous physical execution. Cuts are permanent and hidden from the controller."""

import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from blink.extension import irregular
from blink.plant import machine

from .model import CENTER, LIMIT, NOISE, POWER, REST, exp


def body(seed):
    W, r, d, gains, goal, _ = irregular(seed)
    return W, r, d, gains, goal, None


class Trial:
    def __init__(self, seed, cuts=None, noise=NOISE, dt=0.001, custom=None):
        if custom is None:
            self.config = body(seed)
            self.goal = self.config[4]
            self.m = machine(self.config, dt, 0.10)
        else:
            self.m, self.goal = custom
        self.n = self.m.nu
        import mujoco as mj

        self.d = mj.MjData(self.m)
        self.dt = dt
        self.rng = np.random.default_rng(seed + 17777)
        self.noise = noise
        self.cuts = np.full(self.n, np.inf) if cuts is None else cuts.copy()
        self.armed = None
        self.state = np.r_[0.0, self.m.qpos0, np.zeros(self.m.nv)]
        self.trace = [self.state.copy()]
        self.cmd = []
        self.frames = []
        self.samples = [self.state[[0, 4, 5, 6, 7]][None]]
        self.now = 0.0
        self.readings = []
        self.stages = []
        self.hold = None
        self.peak = 0.0
        self.travel = 0.0
        self.interruptions = []

    def observe(self, tag):
        v = self.rng.normal(size=3)
        Q = Rotation.from_quat(self.state[4:8], scalar_first=True).as_matrix() @ exp(
            v * self.noise / np.linalg.norm(v)
        )
        self.readings.append((tag, len(self.cmd), Q))
        return Q

    def send(self, word, tag):
        if self.armed is not None:
            self.armed(self, word, tag)
        self.stages.append((tag, len(self.cmd)))
        # Keep every torque switch and interruption on its exact physical boundary.
        for j, x in word:
            if not (abs(x) <= LIMIT + 1e-12 and 0 <= j < self.n):
                raise ValueError("Pulse out of range")
            self.cmd.append((j, x))
            t = self.now
            if t < self.cuts[j] < t + 2 * CENTER + x:
                self.interruptions.append((len(self.cmd) - 1, j, self.cuts[j] - t, tag))
            for span, u in [(CENTER + x, POWER), (CENTER, -POWER), (REST, 0.0)]:
                used = min(span, max(0.0, self.cuts[j] - self.now)) if u else 0.0
                if used > 1e-12:
                    self.advance(j, used, u)
                if span - used > 1e-12:
                    self.advance(j, span - used, 0.0)
                self.now += span
            self.trace.append(self.state.copy())
            self.frames.append(self.now)

    def advance(self, j, span, u):
        n = int(np.floor(span / self.dt + 1e-10))
        remain = span - n * self.dt
        for steps, h in ((n, self.dt), (1, remain)):
            if steps < 1 or h < 1.0e-12:
                continue
            self.m.opt.timestep = h
            inputs = np.zeros((steps, self.n))
            inputs[:, j] = u
            data, _ = rollout(self.m, self.d, self.state, inputs)
            p = data[0]
            if abs(p[-1, 0] - self.state[0] - h * steps) > 1e-9:
                raise ArithmeticError("Integration halted")
            self.samples.append(
                p[:: max(1, round(0.04 / self.dt)), :][:, [0, 4, 5, 6, 7]]
            )
            self.state = p[-1].copy()
            self.peak = max(self.peak, float(np.abs(p[:, 14 + self.n :]).max()))
            self.travel = max(self.travel, float(np.abs(p[:, 8 : 8 + self.n]).max()))
            if steps > round(0.05 / self.dt) and u == 0.0:
                self.hold = p[-1 - round(0.05 / self.dt) :].copy()

    def summary(self):
        live = self.cuts >= self.now - 1e-9
        poses = Rotation.from_quat(self.hold[:, 4:8], scalar_first=True)
        e = float(
            np.rad2deg(
                (Rotation.from_matrix(self.goal).inv() * poses).magnitude()
            ).max()
        )
        q = float(abs(self.hold[:, 8 : 8 + self.n][:, live]).max())
        v = float(abs(self.hold[:, 8 + self.n :]).max())
        return {
            "success": e <= 0.25 and q <= 0.001 and v <= 0.001,
            "degrees": e,
            "closure": q,
            "rate": v,
            "live": "".join(map(str, np.flatnonzero(live))),
            "steps": len(self.cmd),
            "reads": len(self.readings),
            "seconds": self.now,
            "speed": self.peak,
            "travel": self.travel,
            "interruptions": self.interruptions,
        }
