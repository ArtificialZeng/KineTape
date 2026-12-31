"""Four loaded poses. Every vertex serves once and its loaded force is erased."""

from functools import lru_cache

import numpy as np


def label(r, s):
    return 2 * (r % 2) + (s + r // 2) % 2


def word(i, j):
    """A grid site connects adjacent black faces in the diagonal coordinates r,s."""
    r, s = (i + j - 1) // 2, (i - j) // 2
    x = np.zeros(4)
    if (i + j) % 2 == 0:  # r to r+1
        x[label(r, s) ^ 1] = 1
        x[label(r + 1, s) ^ 1] = -1
    else:  # s to s+1
        lo = 2 * (1 - r % 2)
        x[lo : lo + 2] = [1, -0.5] if s % 2 == 0 else [0.5, 1]
    return x


@lru_cache(maxsize=1)
def design(L):
    P = np.array([word(i, j) for i, j in np.ndindex(L, L)])
    return P


def block(i, j):
    """Four zero-site equations on the black square with upper left at i,j."""
    assert (i + j) % 2 == 0
    r, s = (i + j) // 2, (i - j) // 2
    corners = ((i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j))
    slots = [label(r - 1, s), label(r, s - 1), label(r + 1, s), label(r, s + 1)]
    X = np.stack([word(*point) for point in corners])
    B = np.zeros((4, 4))
    for k, t in enumerate(slots):
        assert X[k, t] == 0
        for side in (-1, 1):
            B[k, (k + min(0, side)) % 4] = X[(k + side) % 4, t]
    return corners, slots, B


@lru_cache(maxsize=1)
def plan(L):
    plan_ = []
    for i, j in np.ndindex(L + 1, L + 1):
        if (i + j) % 2:
            continue
        corners, slots, B = block(i - 1, j - 1)
        ids = [x * L + y if 0 <= x < L and 0 <= y < L else -1 for x, y in corners]
        if sum(k >= 0 for k in ids) < 2:
            continue
        plan_.append((ids, slots, np.linalg.inv(B)))
    return plan_


def decode(Y):
    """Y = actuator forces / height. Only free channels are referenced."""
    L = int(len(Y) ** 0.5)
    P = design(L)
    if Y.shape != P.shape:
        raise ValueError("need L² by 4")
    K = np.zeros((len(P), len(P)))
    for ids, slots, inverse in plan(L):
        b = [Y[k, t] if k >= 0 else 0.0 for k, t in zip(ids, slots)]
        for u, v, g in zip(ids, ids[1:] + ids[:1], inverse @ b):
            if u >= 0 and v >= 0:
                K[u, v] = K[v, u] = g
    rows, t = np.nonzero((P != 0) & (P != 1))
    np.fill_diagonal(K, (Y[rows, t] - (K @ P)[rows, t]) / P[rows, t])
    return K


def estimate(X, Y, steps=4):
    """Refine for measured position tracking errors. Loaded forces may be NaN."""
    P = design(int(len(Y) ** 0.5))
    K = decode(Y)
    for _ in range(steps):
        K = decode(Y - K @ (X - P))
    return K
