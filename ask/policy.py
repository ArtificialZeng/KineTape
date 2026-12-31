"""Box regret and an adaptive query order. No access to the simulator."""

import numpy as np

from carried.trial import D, H, M
from relay.experiment import DT
from transfer.trial import DZ

HEIGHT = H + DZ
ERR_X = 2e-6
ERR_U = 0.010
LINK = 442.0
GROUND = 377.0
WIDTH = 32
EPS = 0.40


def force_noise():
    z = np.sin(np.pi * (np.arange(WIDTH) + 1) / (WIDTH + 1)) ** 2
    z = np.pad(z / z.sum(), (1, 1))
    c = M / DT**2 * (2 * z - np.roll(z, 1) - np.roll(z, -1)) + D / DT * (
        z - np.roll(z, 1)
    )
    return ERR_U + ERR_X * (abs(c).sum() + GROUND + 8 * LINK) + 1e-7


def interval(first, last, tip, partners, neighbors, w0, *, split):
    """Conservative diagonal bounds from the selected free rows only."""
    dx, dy = last - first
    span = dx[tip]
    if np.any(span < 0.25):
        raise ValueError("insufficient observed travel")
    # External neighbor coefficients use only public physical bounds.
    ext = np.r_[dx, 0.0][neighbors]
    low = dy[tip] + LINK * np.minimum(ext, 0).sum(1) - 2 * force_noise() / H
    high = dy[tip] + LINK * np.maximum(ext, 0).sum(1) + 2 * force_noise() / H
    if split:
        # Direct slope. Partner moved little but is never treated as clamped.
        # The low comparison window preceded the pair change. Even a
        # synchronized *command* can leave a nonzero actual gap there.
        gap = first[0, tip] - first[0, partners]
        a = w0 * (0.20 * dx[partners] + 0.80 * gap)
        b = w0 * (1.80 * dx[partners] - 0.80 * gap)
        low += np.minimum(a, b)
        high += np.maximum(a, b)
        return np.stack((low, high)) / span
    # Before hidden changes recover d-w, then add the whole future range.
    leak = dx[partners] - span
    low += LINK * np.minimum(0, leak)
    high += LINK * np.maximum(0, leak)
    return np.stack((low / span + 0.20 * w0, high / span + 1.80 * w0))


def decide(box, ids, p):
    """Exact worst static regret over an outer product of diagonal intervals."""
    lo, hi = HEIGHT * box
    optimistic = lo[ids] + p
    bottom = optimistic.max(axis=1)
    pivot = bottom.argmin()
    # If i is absent from the cheapest low triangle, raising i cannot change
    # the optimum. Only three high-coordinate scenarios need a second look.
    best = np.full(len(lo), bottom[pivot])
    for i in ids[pivot]:
        best[i] = np.where(ids == i, hi[ids] + p, optimistic).max(axis=1).min()
    regret = (hi[ids] + p - best[ids]).max(axis=1)
    k = int(regret.argmin())
    return k, float(max(0.0, regret[k])), bottom


def rank(box, ids, p, available):
    """Order uncertain pads by their best attainable triangle, worst tip first."""
    lo, hi = HEIGHT * box
    price = (lo[ids] + p).max(1)
    order = np.argsort(price, kind="stable")
    sequence = np.argsort(-(hi[ids] + p), axis=1, kind="stable")
    queue = np.take_along_axis(ids, sequence, axis=1)[order].ravel()
    return list(dict.fromkeys(int(i) for i in queue if available[i]))
