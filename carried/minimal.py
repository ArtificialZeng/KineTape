"""Minimal nonnegative three-height design, retaining exactly 3L²−2L scalars.
All expressions are local. The output arrays store only existing grid slots."""

import numpy as np

from .code import block, word


def masks(L):
    X = np.array([word(i, j) for i, j in np.ndindex(L, L)])
    return np.where(X < 0, 0.5, X)


def faces(L):
    for i, j in np.ndindex(L + 1, L + 1):
        if (i + j) % 2:
            continue
        vertices, slots, B = block(i - 1, j - 1)
        B[B < 0] = 0.5
        ids = [x * L + y if 0 <= x < L and 0 <= y < L else -1 for x, y in vertices]
        sides = [k for k in range(4) if ids[k] >= 0 and ids[(k + 1) % 4] >= 0]
        if sides:
            assert len(sides) in (1, 4)
            yield ids, slots, sides, B[np.ix_(sides, sides)]


def keep(L):
    valid = masks(L) == 0.5
    for ids, slots, sides, _ in faces(L):
        for k in sides:
            valid[ids[k], slots[k]] = True
    return valid


def solve(Y):
    L = int(len(Y) ** 0.5)
    P = masks(L)
    adj = np.zeros(L * L)
    edges = {}
    t = np.argmax(P == 0.5, axis=1)
    for ids, slots, sides, B in faces(L):
        b = [Y[ids[k], slots[k]] for k in sides]
        for k, g in zip(sides, np.linalg.solve(B, b)):
            u, v = ids[k], ids[(k + 1) % 4]
            edges[min(u, v), max(u, v)] = g
            adj[u] += g * P[v, t[u]]
            adj[v] += g * P[u, t[v]]
    return 2 * (Y[np.arange(L * L), t] - adj), edges
