"""Infer the location of an unlabelled inertial package and the remaining scale ambiguity."""

from dataclasses import dataclass

import numpy as np
from scipy.signal import fftconvolve

from catfall.motion import HZ
from spindle.policy import Wait, ancestry


@dataclass
class Map:
    parent: np.ndarray
    score: np.ndarray
    site: int
    delta: complex
    center: complex
    slopes: np.ndarray
    h: float | None
    scatter: float

    def physical(self, b, h):
        # h = unloaded mass divided by payload mass
        theta = 1 / (1 + h)
        f = self.score / (theta + self.score)
        mass = np.linalg.solve(ancestry(self.parent).T, f)
        stroke = -self.delta * (1 + h) * b / f
        return stroke, np.r_[mass, 1 - mass.sum()] * h


def tree(law):
    b = law.cargo
    change = law.added * np.outer(b.conj(), b)
    before = law.z * law.inertia - change
    gram = (before / change).real
    s = 1 / gram.diagonal()
    if min(s) <= 0:
        raise Wait("scale")
    # Each earlier port is either an ancestor (its diagonal value) or
    # disjoint (one common negative value). Fit a whole ancestor path at a
    # time in coefficient units, so weak leaf-leaf ratios carry little weight.
    neg = gram[gram < 0]
    other = float(np.median(neg)) if len(neg) else -1.0
    order = np.argsort(-s)
    parent = np.full(len(s), -1)
    root = np.zeros(len(s), dtype=bool)
    paths = {-1: root}
    for i, j in enumerate(order):
        priors = order[:i]
        candidates = np.array([-1, *priors])
        masks = np.array([paths[a][priors] for a in candidates])
        predicted = np.where(masks, 1 / s[priors], other)
        errs = (predicted - gram[j, priors]) * abs(change[j, priors])
        parent[j] = candidates[np.argmin(np.sum(errs**2, axis=1))]
        paths[j] = paths[parent[j]].copy()
        paths[j][j] = True
    return parent, s


def filtered(obs, acc):
    # Integrate all columns against the same weight before regression.
    rot = np.exp(1j * obs[:, 0])
    data = np.column_stack([rot, rot[:, None] * obs[:, 1:]])
    cols = np.column_stack(
        (np.diff(data, n=2, axis=0) * HZ**2, rot[1:-1], rot[1:-1] * acc)
    )
    w = np.hanning(37)[1:-1] ** 2
    if len(cols) < len(w) + 20:
        raise Wait("short")
    return fftconvolve(cols, w[:, None] / w.sum(), mode="valid", axes=0)[::5]


def fit(obs, acc, t, law):
    parent, s = tree(law)
    b = law.cargo
    # Each interval ends at the shared capture pose. Drop the impulse itself.
    if len(acc) != len(obs) - 2:
        raise ValueError("missing acceleration frames")
    x = filtered(obs[: t + 1], acc[: t - 1])
    y = filtered(obs[t:], acc[t:])
    rows = np.vstack((x, y))
    A = rows[:, :-1]
    jump = np.r_[np.zeros(len(x)), y[:, :-2] @ np.r_[1, b]]
    M = np.column_stack([A, -jump])
    response = rows[:, -1]
    coef, _, rank, _ = np.linalg.lstsq(M, response, rcond=1.0e-10)
    if rank != M.shape[1]:
        raise Wait("rank")
    delta = coef[-1]
    if abs(delta) < 1.0e-6 or min(abs(b)) < 1.0e-5:
        raise Wait("signal")
    slopes = coef[1:-2]
    ratio = slopes / (delta * b)
    on = ratio.real < 0
    paths = np.vstack((np.zeros(len(b), dtype=bool), ancestry(parent)))
    candidates = np.flatnonzero((paths == on).all(axis=1))
    if len(candidates) != 1:
        raise Wait("location")
    site = int(candidates[0] - 1)
    # Off-path derivatives share one coefficient p. Path derivatives remain
    # nuisance variables so errors in s cannot leak straight into the metric fit.
    h = None
    if not on.all():
        design = np.column_stack(
            (
                M[:, 0],
                M[:, 1 : 1 + len(b)][:, on],
                M[:, 1 : 1 + len(b)][:, ~on] @ b[~on],
                M[:, -2:],
            )
        )
        sol = np.linalg.lstsq(design, response, rcond=1.0e-10)[0]
        delta = sol[-1]
        h = float((sol[-3] / delta).real - 1)
        if not 0 < h < 100:
            raise Wait("fraction")
    scatter = float(np.sqrt(np.mean(abs(M @ coef - response) ** 2)))
    return Map(parent, s, site, delta, coef[0] - delta, slopes - delta * b, h, scatter)
