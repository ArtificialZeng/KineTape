"""Estimate inverse dynamics using windowed position and effort histories."""

import numpy as np
from scipy.sparse import csr_matrix

from glide.drive import DT, METER, trajectory
from glide.dynamics import Predictor, regressor
from stranger.policy import targets


def windows(count, width=196, stride=20):
    t = np.arange(width) + 0.5
    h = np.sin(np.pi * t / width) ** 4
    h /= h.sum()
    offsets = np.arange(count - width, -1, -stride)[::-1]
    if len(offsets) < 10:
        raise ValueError("short record")
    ix = (offsets[:, None] + np.arange(width)).ravel()
    return csr_matrix(
        (np.tile(h, len(offsets)), ix, np.arange(len(offsets) + 1) * width),
        shape=(len(offsets), count),
    )


def difference(q):
    v = np.diff(q, axis=0) / DT
    return q[1:-1], v[:-1], np.diff(v, axis=0) / DT


class Windowed(Predictor):
    def __init__(self, body, position, effort):
        if len(position) != len(effort) + 1:
            raise ValueError("record mismatch")
        q, v, a = difference(position)
        Y = regressor(body, q, v, a)
        w = windows(len(q))
        X = (w @ Y.reshape(len(q), -1)).reshape(-1, 13 * body.n)
        self.factor(body, X, (w @ effort[1:]).ravel(), METER)

    def acceleration(self, q, v, u):
        # Recover the effective mass matrix and bias from the fitted law.
        h, n = q.shape
        run = np.vstack([np.zeros(n), np.eye(n)])
        Y = regressor(
            self.body,
            np.repeat(q, n + 1, axis=0),
            np.repeat(v, n + 1, axis=0),
            np.tile(run, (h, 1)),
        )
        y = (Y @ self.theta).reshape(h, n + 1, n)
        M = (y[:, 1:] - y[:, :1]).transpose(0, 2, 1)
        eig = np.linalg.eigvalsh(M)
        if eig.min() <= 0.01:
            raise ValueError("indefinite mass at transfer")
        return np.linalg.solve(M, (u - y[:, 0])[..., None])[..., 0]

    def terminal(self, q, u, L=40):
        # Recover terminal velocity as a correction to a long chord. Average
        # over several lengths to de-emphasize any one earlier noisy reading.
        v = np.diff(q[-L - 1 :], axis=0) / DT
        a = self.acceleration(q[-L:-1], v[:-1], u[-L + 1 :])
        tail = np.vstack([np.cumsum(a[::-1], axis=0)[::-1], np.zeros(self.body.n)]) * DT
        chords = (q[-1] - q[-L - 1 : -1]) / (DT * np.arange(L, 0, -1)[:, None])
        corrected = (
            chords + np.cumsum(tail[::-1], axis=0)[::-1] / np.arange(L, 0, -1)[:, None]
        )
        return np.mean(corrected[: L // 2], axis=0)


def propose(body, tip, goal, q, u):
    fit = Windowed(body, q, u)
    velocity = fit.terminal(q, u)
    end = targets(body, np.array([tip]), goal[None], q[-1])
    path = trajectory(q[-1], velocity, end)
    diag = fit.test(*(p[::25] for p in path))
    diag.update(
        ik=float(np.linalg.norm(body.forward(end)[0][tip] - goal)),
        peak_q=float(np.max(abs(path[0]))),
    )
    return fit, path, end, diag
