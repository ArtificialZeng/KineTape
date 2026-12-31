"""Test omitted motors in the frame transported by a fitted chain."""

import numpy as np

from bough.infer import Identity
from fingertip.identify import blocks, discover
from fingertip.policy import coordinates
from reach.flow import repair
from ripple.learn import visible


def proposal(z, p):
    if not 2 <= z.shape[1] <= 9:
        raise ValueError("unsupported path size")
    fits = {tuple(b.motors): (b, r) for b, r, _, _ in discover(z, p)}
    for _ in range(2):
        b, rms = min(fits.values(), key=lambda x: x[1])
        if rms <= 60.0e-6:
            break
        for model, r, _ in repair(b, z, p):
            key = tuple(model.motors)
            if key not in fits or fits[key][1] > r:
                fits[key] = (model, r)
    return sorted(fits.values(), key=lambda x: x[1])[:4]


def missing(body, z, p, q, off):
    # A missing last-joint displacement v*q_j is carried by the fitted rotation.
    pred, J, *_ = blocks(coordinates(body), z[:, body.motors])
    R = J[:, :, :3]
    A = J.reshape(-1, J.shape[-1])
    T = (
        (q[:, off, None, None] * R[:, None, :, :])
        .transpose(0, 2, 1, 3)
        .reshape(len(A), -1)
    )
    T -= A @ np.linalg.lstsq(A, T, rcond=1.0e-8)[0]
    residual = (p - pred).ravel()
    scores = []
    for i in range(len(off)):
        H = T[:, 3 * i : 3 * i + 3]
        scores.append(np.linalg.norm(H @ np.linalg.lstsq(H, residual, rcond=None)[0]))
    return off[np.argmax(scores)]


class Chain(Identity):
    def __init__(self, q, xyz):
        self.p = xyz
        self.vis = np.flatnonzero(visible(q, xyz) > 5.5)
        self.history = []
        for _ in range(3):
            self.z = q[:, self.vis]
            fits = proposal(self.z, xyz)
            self.guesses = [b for b, _ in fits]
            best, self.rms = fits[0]
            self.history.append([self.vis, self.rms])
            off = np.setdiff1d(np.arange(q.shape[1]), self.vis)
            if self.rms <= 60.0e-6 or not len(off) or len(self.history) == 3:
                break
            j = missing(best, self.z, xyz, q, off)
            self.vis = np.sort(np.append(self.vis, j))
        # Known family. Infer the path, all remaining drives share its flange.
        self.D = np.zeros((q.shape[1],) * 2, bool)
        self.D[np.ix_(self.vis, off)] = True
        self.S = self.D | self.D.T | np.eye(len(self.D), dtype=bool)
        self.S[np.ix_(self.vis, self.vis)] = True
