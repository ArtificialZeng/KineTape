"""All-direction static law in motor coordinates. No center of mass labels."""

from dataclasses import dataclass

import numpy as np

from stranger.policy import Evidence, Policy, targets
from stranger.sense import detect, norm

UP = np.array([0.0, 0.0, 1.0])
OFFSET = 0.065
MASS = 0.26
GRAVITY = 9.81
CAP = 0.045


def field(body, state):
    """Return one n by 5n coefficient matrix per unit up axis and spring bias."""
    n = body.n
    _, rot, _, _, er, _ = state
    J, err = body.jacobian(state)
    A = np.zeros((3, n, 5 * n))
    A[:, :, :n] = J[1:].transpose(1, 2, 0)
    d = err[:, 1:].copy()
    for i, j, m, k, w, v, ew, ev in body.edges:
        if k == "P":
            continue
        omega = rot[i] @ w
        mask = body.desc[m, 1:]
        # column l equals omega cross (R_link e_l)
        V = np.cross(omega, rot[1:].transpose(0, 2, 1)) * mask[:, None, None]
        A[:, m, n : 4 * n] = V.reshape(-1, 3).T
        d[m] += mask * OFFSET * (ew + norm(omega) * (er[i] + er[1:]))
    return GRAVITY * A, GRAVITY * MASS * d.sum(axis=1)


def law(body, q, state):
    A, d = field(body, state)
    B = np.zeros_like(A[0])
    B[:, -body.n :] = np.diag(q)
    return np.concatenate([B[None], A]), d


def readout(body, q, state, up=UP):
    F, d = law(body, q, state)
    return F[0] + np.einsum("g,gij->ij", up, F[1:]), d


class Compatible(Evidence):
    def __init__(self, body, frames):
        self.body = body
        n = body.n
        pairs = [readout(body, f.q, body.measure(f), f.up) for f in frames]
        self.X = np.vstack([a for a, b in pairs])
        self.d = np.concatenate([d + body.lim.hold for a, d in pairs])
        self.y = np.hstack([f.u for f in frames])
        self.lo = np.repeat([0.04, -MASS * OFFSET, 0.1], [n, 3 * n, n])
        self.hi = np.repeat([MASS, MASS * OFFSET, 1.40], [n, 3 * n, n])
        self.mid = (self.lo + self.hi) / 2
        self.rad = (self.hi - self.lo) / 2
        self.C = np.vstack([self.X, -self.X])
        self.b = np.r_[self.y + self.d, -self.y + self.d]
        self.bounds = list(zip(self.lo, self.hi))
        self.highs_options = {"threads": 1}

    def chart(self, F, d):
        n = self.body.n
        lo, hi, _ = self.intervals(F.reshape(4 * n, -1))
        tab = (lo + hi).reshape(4, n) / 2
        radius = (hi - lo).reshape(4, n) / 2
        return tab, radius[0] + norm(radius[1:].T) + d

    def design(self, q, previous, F, rng, mode):
        # Use a working ellipsoid for experiment design only. Certification
        # always uses the bounded-error linear programs.
        n = self.body.n
        A = self.X / self.d[:, None]
        inv = np.linalg.inv(np.diag(self.rad**-2) + A.T @ A)
        target = F.reshape(4 * n, -1)
        base = target @ inv
        variance = (base * target).sum(axis=1)

        def score(item):
            x, up = item
            G, d = readout(self.body, x, self.body.forward(x), up)
            cross = base @ G.T
            V = np.diag((d + self.body.lim.hold) ** 2) + G @ inv @ G.T
            reduction = (cross * np.linalg.solve(V, cross.T).T).sum(axis=1)
            resid = np.maximum(0.0, variance - reduction).reshape(4, n).sum(0)
            cost = norm(x - previous) + norm(q - x)
            return (resid.max() + resid.mean()) * (1 + 0.028 * cost)

        search = []
        for _ in range(16):
            direction = rng.choice([-1.0, 1.0], n)
            search.extend(
                [direction * rng.uniform(0.34, 0.71, n), rng.uniform(-0.68, 0.68, n)]
            )
        search.extend(
            [0.55 * q, -0.48 * np.sign(previous), np.clip(-1.8 * previous, -0.68, 0.68)]
        )
        # The same waypoint proposals are used in each arm.
        vectors = rng.normal(size=(len(search), 3))
        vectors /= norm(vectors)[:, None]
        if mode == "fixed":
            vectors[:] = UP
        if mode == "cycle":
            vectors[:] = np.eye(3)[(len(self.y) // n - 2) % 3]
        return min(zip(search, vectors, strict=True), key=score)


@dataclass
class Contract:
    q: np.ndarray
    chart: np.ndarray
    radius: np.ndarray
    reach: float

    def holding(self, up):
        return np.r_[1, up] @ self.chart


class Navigator(Policy):
    def choose(self):
        self.next_up = UP
        k = len(self.frames)
        if k < 2:
            return self.next().command
        body, _ = detect(self.f0, self.frames, self.lim)
        if body is None:
            return self.rng.uniform(-0.55, 0.55, self.n)
        self.body = body
        if self.count is None:
            self.count = k
        ev = Compatible(body, self.frames)
        self.fit = ev
        q = targets(body, self.tips, self.goal, self.frames[-1].q)
        state = body.forward(q)
        reach = float(max(norm(state[0][self.tips] - self.goal) + state[3][self.tips]))
        F, d = law(body, q, state)
        tab, r = ev.chart(F, d)
        self.last = Contract(q, tab, r, reach)
        if r.max() <= CAP and reach <= self.lim.reach:
            return self.last
        motion, self.next_up = ev.design(q, self.frames[-1].q, F, self.rng, self.mode)
        return motion
