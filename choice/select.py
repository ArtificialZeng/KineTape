"""A terminal minimax score from one scalar per pad."""

from itertools import combinations

import numpy as np

from carried.trial import H, geometry
from transfer.trial import DZ


def triangles(L, eligible, com, mass):
    xy = geometry(L)
    ids = np.array(list(combinations(np.flatnonzero(eligible), 3)), dtype=int).reshape(
        -1, 3
    )
    points = xy[ids]
    delta = np.roll(points, -1, axis=1) - points
    sep = np.abs(delta).sum(axis=2).min(axis=1) / 0.04
    offset = np.array(com) - points
    cross = delta[:, :, 0] * offset[:, :, 1] - delta[:, :, 1] * offset[:, :, 0]
    dist = cross / np.linalg.norm(delta, axis=2)
    inside = (dist.min(axis=1) >= 0.040) | (dist.max(axis=1) <= -0.040)
    valid = inside & (sep > 2.5)
    ids, cross = ids[valid], cross[valid]
    pressure = np.roll(cross, -1, axis=1) * (mass * 9.81 / cross.sum(axis=1))[:, None]
    ok = pressure.min(axis=1) >= 0.36
    return ids[ok], pressure[ok]


def cost(diagonal, options):
    ids, p = options
    return ((H + DZ) * diagonal[ids] + p).max(axis=1)


def load(n, options, idx):
    p = np.zeros(n)
    p[options[0][idx]] = options[1][idx]
    return p
