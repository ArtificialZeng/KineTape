"""One two-sided exchange. Only the timing of paired tips is changed online."""

import copy

import mujoco as mj
import numpy as np

from carried.trial import H, Meter, change, reduce_window, smooth, split
from choice.plant import servo
from choice.screen import LIMIT_KG, masses
from choice.select import triangles
from relay.experiment import build
from relay.model import grid
from transfer.trial import HALF, SHIFT

from .policy import ERR_U, ERR_X, WIDTH, interval

STAGE = 336
START = 384
ROUNDS = 6
SLOT = 160
FINISH = START + ROUNDS * SLOT
UP = FINISH + 320
TOTAL = UP + HALF


def layout(L):
    i, j = np.indices((L, L))
    return ((i + j // 2) % 2 == 1).ravel()


def curve(t, start, width):
    return smooth(max(0.0, min(1.0, (t - start) / width)))


class Plant:
    def __init__(self, seed, L):
        self.seed = seed
        n = L * L
        _, self.m, self.old, _, self.meta = build(seed, L)
        self.n = n
        self.b = layout(L)
        self.d = mj.MjData(self.m)
        self.x = H * (~self.b)
        self.v = np.zeros(n)
        self.d.qpos[:n] = self.x
        self.d.qpos[n + 2] = 0.021 + H - 2e-6
        self.mem = self.old @ self.x - 200 * self.x
        self.p = split(self.meta, ~self.b)
        self.next_p = split(self.meta, self.b)
        rng = np.random.default_rng(seed * 89)
        self.tips = np.flatnonzero(self.b)[::2] + rng.integers(2, size=n // 4)
        self.partners = self.tips ^ 1
        eligible = np.zeros(n, dtype=bool)
        eligible[self.tips] = True
        plans, p = triangles(L, eligible, self.meta["com"], self.meta["mass"])
        keep = masses(self.meta, plans) < LIMIT_KG
        self.plans = plans[keep]
        self.press = p[keep]
        inverse = np.full(n, -1)
        inverse[self.tips] = np.arange(n // 4)
        self.ids = inverse[self.plans]
        self.w0 = -self.old[self.tips, self.partners]
        edges = [(i, j) for i, j in grid(L)[1] if self.old[i, j] < 0]
        self.edge_idx = np.array(
            [i for i, (a, b) in enumerate(edges) if self.b[a] and self.b[b]], dtype=int
        )
        self.hidden_ids = np.array(
            [[edges[j][0], edges[j][1]] for j in self.edge_idx], dtype=int
        )
        self.neighbors = np.full((len(self.tips), 3), -1, dtype=int)
        for k, i in enumerate(self.tips):
            ext = [
                j
                for j in [i - L, i + L, i - 1, i + 1]
                if 0 <= j < n
                and (abs(i - j) == L or i // L == j // L)
                and not self.b[j]
            ]
            self.neighbors[k, : len(ext)] = ext
        self.meter = Meter(n)
        self.pos = [self.x.copy()]
        self.ctrl = []
        self.early = np.zeros(n, dtype=bool)
        self.path = self.work = 0.0
        self.max_speed = 0.0
        self.bad = 0
        self.tick = 0
        self.noise = rng.uniform(-ERR_X, ERR_X, (TOTAL + 1, n))
        self.effort = rng.uniform(-ERR_U, ERR_U, (ROUNDS + 2, n))
        m = self.m
        a = m.jnt_stiffness[:n].copy()
        self.base = m.tendon_stiffness.copy()
        self.body = change(m, self.old, rng)
        self.after = m.tendon_stiffness.copy()
        self.after[self.edge_idx] = self.base[self.edge_idx]
        for j, (i, k) in zip(self.edge_idx, self.hidden_ids, strict=True):
            delta = self.body[i, k] + self.base[j]
            self.body[i, i] += delta
            self.body[k, k] += delta
            self.body[i, k] = self.body[k, i] = -self.base[j]
        final = m.jnt_stiffness[:n].copy()
        for t in range(1, SHIFT + 1):
            s = smooth(t / SHIFT)
            m.jnt_stiffness[:n] = (1 - s) * a + s * final
            m.tendon_stiffness[:] = (1 - s) * self.base + s * self.after
            self.step()
        self.run(STAGE)
        self.sync = self.read(STAGE, 1, np.arange(len(self.tips)))
        self.initial = self.bounds(
            self.read(45 + WIDTH, 0, np.arange(len(self.tips))),
            self.sync,
            np.arange(len(self.tips)),
            False,
        )
        self.snapshot = self.save()

    def bounds(self, first, last, ix, split_motion):
        return interval(
            first,
            last,
            self.tips[ix],
            self.partners[ix],
            self.neighbors[ix],
            self.w0[ix],
            split=split_motion,
        )

    def save(self):
        return (
            copy.copy(self.d),
            self.mem.copy(),
            self.x,
            self.v,
            self.early.copy(),
            self.tick,
            self.work,
            self.path,
            self.max_speed,
            self.bad,
        )

    def restore(self, s):
        (
            d,
            mem,
            self.x,
            self.v,
            early,
            self.tick,
            self.work,
            self.path,
            self.max_speed,
            self.bad,
        ) = s
        self.d, self.mem, self.early = copy.copy(d), mem.copy(), early.copy()
        del self.pos[self.tick + 1 :]
        del self.ctrl[self.tick :]
        del self.meter.rows[self.tick :]

    def branch(self, world):
        self.restore(self.snapshot)
        truth = self.body.diagonal().copy()
        rng = np.random.default_rng(self.seed * 137 + world)
        old = self.base[self.edge_idx]
        new = old * rng.uniform(0.2, 1.8, len(old))
        for (i, j), v in zip(self.hidden_ids, new - old, strict=True):
            truth[i] += v
            truth[j] += v
        for t in range(1, SHIFT + 1):
            s = smooth(t / SHIFT)
            self.m.tendon_stiffness[self.edge_idx] = (1 - s) * old + s * new
            self.step()
        self.run(START)
        return truth[self.tips]

    def step(self, batch=None, start=0):
        t = self.tick + 1
        if t <= UP:
            final = curve(t, FINISH, 320)
            x = 0.42 * curve(t, 0, 300) + 0.004 * curve(t, 0, UP) + 0.146 * final
            rise = np.where(self.early, 1.0, final)
            if batch is not None:
                rise[batch] = curve(t, start, 100)
            y = H * np.where(self.b, x + 0.43 * rise, 1.0)
            p = self.p
        else:
            y = H * np.where(self.b, 1.0, smooth(smooth(1.0 - (t - UP) / HALF)))
            p = self.next_p
        u, nv = servo(self.d, self.mem, self.x, self.v, y, p)
        self.meter.step(self.m, self.d, u)
        if t <= FINISH and any(self.b[i] for i in self.meter.ids):
            self.bad += 1
        pos = self.d.qpos[: self.n].copy()
        self.work += float(np.maximum(0.0, u * (pos - self.pos[-1])).sum())
        self.max_speed = max(self.max_speed, float(abs(nv).max()))
        self.path += float(abs(y - self.x).sum())
        self.x, self.v = y, nv
        self.pos.append(pos)
        if t <= FINISH:
            u[~self.b] = np.nan
            self.ctrl.append(u)
        self.tick = t

    def run(self, t):
        while self.tick < t:
            self.step()

    def read(self, end, k, ix):
        start = end - WIDTH
        # All incoming pads stay strictly below the plate during every reading.
        x = np.array(self.pos[start - 1 : end + 1]) + self.noise[start - 1 : end + 1]
        xx, yy = reduce_window(x, np.array(self.ctrl[start:end]))
        out = np.full(self.n, np.nan)
        out[self.tips[ix]] = (yy + self.effort[k] / H)[self.tips[ix]]
        return np.stack([xx, out])

    def query(self, k, ix):
        start = START + SLOT * k
        assert self.tick == start
        active = self.tips[ix]
        for _ in range(SLOT):
            self.step(active, start)
        self.early[active] = True
        obs = self.read(self.tick, k + 2, ix)
        return self.bounds(self.sync, obs, ix, True)

    def finish(self):
        self.run(TOTAL)
        if self.d.warning.number.any() or not np.isfinite(self.d.qpos).all():
            raise RuntimeError("solver warning")
        q = self.meter.metrics()
        q.update(
            contaminated=int(self.bad),
            matched=self.meter.ids == set(np.flatnonzero(self.b)),
            positive_J=self.work,
            path_m=self.path,
            peak_speed=self.max_speed,
        )
        return q
