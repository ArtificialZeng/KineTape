"""Dimension-independent construction. Unknowns are scalar ground and edge springs."""

from math import isqrt

import numpy as np


def period(d):
    p = 2 * d + 1
    while any(p % k == 0 for k in range(2, isqrt(p) + 1)):
        p += 2
    return p


def masks(shape):
    """Return d+1 common/stripe poses, followed by one sparse marker pose."""
    coords = np.indices(shape)
    code = sum(j * x for j, x in enumerate(coords, 1)) % period(len(shape))
    return np.stack([np.ones(shape), *(1 - 2 * (x % 2) for x in coords), code == 0])


def readout(ground, links, P):
    """Synthetic equilibrium oracle. links[j] omits the last site on axis j."""
    F = P * ground
    for j, k in enumerate(links):
        v = np.moveaxis(P, j + 1, -1)
        w = np.moveaxis(k, j, -1)
        y = np.moveaxis(F, j + 1, -1)
        tension = (v[..., :-1] - v[..., 1:]) * w
        y[..., :-1] += tension
        y[..., 1:] -= tension
    return F


def identify(F, stable=True):
    """Last column directly measures the incoming edge at each marker."""
    a = F[0]
    P = masks(a.shape)
    edges = []
    for j in range(a.ndim):
        sums = np.moveaxis((F[j + 1] * P[j + 1] - a) / 2, j, -1)
        marker = np.moveaxis(P[-1], j, -1)
        edge = np.empty_like(sums[..., :-1])
        left = 0.0
        for i in range(edge.shape[-1]):
            right = sums[..., i] - left
            if stable:
                right = np.where(
                    marker[..., i + 1], -np.moveaxis(F[-1], j, -1)[..., i], right
                )
            edge[..., i] = right
            left = right
        edges.append(np.moveaxis(edge, -1, j))
    return a, edges


def task_basis(K, L):
    """Baseline and 2d+1 independent omissions in d=2. Return forces per unit lift."""
    from .model import extension

    a, b = np.indices((L, L))
    code = (a + 2 * b).ravel() % 5
    return np.stack([extension(K, code != c, 1.0)[1] for c in range(-1, 5)])


def inverse_tasks(tasks, L):
    """Reconstruct K from six static compensation plans in d=2."""
    from .model import grid

    a, b = np.indices((L, L))
    code = (a + 2 * b).ravel() % 5
    anchor = tasks[0]
    gap = np.zeros((L * L, L * L))
    for i, j in grid(L)[1]:
        for u, v in [(i, j), (j, i)]:
            gap[u, v] = tasks[1 + code[v], u] - anchor[u]
    z = 1 - gap.sum(axis=0) / anchor
    if np.any(z <= 0):
        raise ValueError("not admissible exact task data")
    return np.diag(anchor / z) - gap / z
