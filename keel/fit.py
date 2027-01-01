"""Eliminate the unknown link inertias before updating the load frame."""

from dataclasses import dataclass

import numpy as np

from tare.coeff import fit
from tare.goal import error
from tare.proprio import gains, prepare, proxy
from tare.recover import recover

from .transport import home, move


def initial(a, b, u, v):
    M = prepare(a, b, u, v)
    k = gains(*M)
    k *= 0.5 / (np.diag(M[1] - M[0]) @ k)
    A = fit(proxy(a, u, k))
    B = fit(proxy(b, v, k))
    f, parent, r = recover(A, B, tracking=True)
    return f, parent, r, k, A, B


def indices(n):
    j, i = np.tril_indices(n, -1)
    k, l = np.tril_indices(n)
    a, b, c = np.where(
        (np.arange(n)[:, None, None] >= np.arange(n)[None, None, :])
        & (np.arange(n)[None, :, None] <= np.arange(n)[None, None, :])
    )
    d, e, g = np.where(
        (np.arange(n)[:, None, None] > np.arange(n)[None, None, :])
        & (np.arange(n)[None, :, None] < np.arange(n)[None, None, :])
    )
    return j, i, k, l, a, b, c, d, e, g


@dataclass
class Station:
    q: np.ndarray
    delta: np.ndarray
    std: np.ndarray


class Evidence:
    def __init__(self, B, f, r):
        self.n = n = len(f.W)
        self.r = r
        self.o = o = f.order
        self.ids = indices(n)
        j, i, k, l, a, b, c, d, e, g = self.ids
        self.labels = np.r_[j, np.arange(n), k, a, d]
        self.rows = np.arange(len(self.labels))
        self.obs = np.r_[
            B.mass[o[i], o[j]],
            B.static[o] / 9.81,
            B.stiffness[o[l], o[k]] / 9.81,
            B.derivative[o[b], o[c], o[a]],
            B.derivative[o[e], o[d], o[g]],
        ]
        self.std = np.repeat(
            [0.025, 0.08, 4.0, 1.0, 1.0], list(map(len, [j, o, k, a, d]))
        )
        self.noise = np.clip(r.rms, 0.00007, 0.003)
        self.prior = r.sol.jac
        self.x = r.sol.x
        self.tri = np.triu_indices(n)
        self.obs = self.obs / self.std
        self.reg = 2.0e-4 * np.tile(
            [0.04, 0.2, 0.2, 0.2, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], n
        )

    def base(self, f):
        m, D, h, K = home(f)
        j, i, k, l, a, b, c, d, e, g = self.ids
        p, w = f.P, f.W
        twist = np.column_stack(
            (np.cross(w[e], p[g]) - np.cross(w[g], p[e]), np.cross(w[e], w[g]))
        )
        from .transport import BASE

        F = (BASE @ np.column_stack((p, w)).T).transpose(2, 0, 1)
        y = np.einsum("nbj,nj->nb", F[d], twist)
        return (
            np.vstack([m[j, :, i], h, K[k, :, l], D[a, :, b, c], y]) / self.std[:, None]
        )

    def field(self, f, q):
        A = move(f, q)
        i, j = self.tri
        return A[:, :, i, j].reshape(-1, len(i)).T

    def linearize(self, x, readings=()):
        r = self.r
        f = r.to_frame(x)
        n = self.n
        a = self.base(f)
        A = np.zeros((len(a), n, 10))
        A[self.rows, self.labels] = a
        A = A.reshape(len(a), -1)
        U = [A]
        z = [self.obs]
        for pt in readings:
            U.append(self.field(f, pt.q) / pt.std[:, None])
            z.append(pt.delta / pt.std)
        U = np.vstack(U)
        z = np.concatenate(z)
        G = U.T @ U + np.diag(self.reg**2)
        C = np.linalg.solve(G, U.T @ z)
        cur = U @ C - z

        def forward(frame):
            z = [np.einsum("ij,ij->i", self.base(frame), C.reshape(n, 10)[self.labels])]
            for pt in readings:
                z.append((self.field(frame, pt.q) @ C) / pt.std)
            return np.concatenate(z)

        y = cur + z
        step = 1.0e-6 * np.maximum(1.0, abs(x))
        around = [r.to_frame(x + dx) for dx in np.diag(step)]
        J = (np.stack([forward(h) for h in around], axis=1) - y[:, None]) / step
        Gi = np.linalg.inv(G)
        coupling = -Gi @ (U.T @ J)
        Jstar = J + U @ coupling
        P = self.prior
        H = (
            Jstar.T @ Jstar
            + P.T @ P
            + (self.reg[:, None] * coupling).T @ (self.reg[:, None] * coupling)
        )
        L = np.linalg.inv(H + 1.0e-11 * np.eye(len(x)))
        dx = -L @ (J.T @ cur + P.T @ (P @ (x - self.x)))
        return Estimate(
            self, x, f, C, Gi, L, coupling, step, around, dx, np.sqrt(np.mean(cur**2))
        )

    def solve(self, readings=(), steps=2):
        x = self.x.copy()
        for _ in range(steps):
            s = self.linearize(x, readings)
            factor = max(
                1.0, np.linalg.norm(s.dx[:9]) / 0.20, np.linalg.norm(s.dx[9:18]) / 4.0
            )
            x += s.dx / factor
        return self.linearize(x, readings)


@dataclass
class Estimate:
    model: Evidence
    x: np.ndarray
    f: object
    C: np.ndarray
    Gi: np.ndarray
    L: np.ndarray
    coupling: np.ndarray
    step: np.ndarray
    around: list
    dx: np.ndarray
    rms: float

    def diff(self, fn):
        y = fn(self.f)
        return y, (
            np.stack([fn(h) for h in self.around], axis=1) - y[:, None]
        ) / self.step

    def aim(self, q, q0, dq, h):
        return self.diff(lambda f: error(f, q, q0, dq, h))

    def predict(self, q):
        A = self.model.field(self.f, q)
        y, J = self.diff(lambda f: self.model.field(f, q) @ self.C)
        return y, J + A @ self.coupling, A @ self.Gi @ A.T
