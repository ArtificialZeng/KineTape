"""One monotone, loaded exchange. Same per-row and per-column command multisets."""

import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import spsolve

from carried.trial import smooth
from relay.model import grid


def roles(L):
    _i, j = np.indices((L, L))
    incoming = (j + 1) // 2 % 2 == 1
    return incoming.ravel()


def offsets(L, schedule):
    if isinstance(schedule, tuple):
        return np.array(schedule, dtype=int)
    if L == 9:
        good = np.arange(L) % 2
        flat = np.array([0, 0, 0, 1, 1, 1, 1, 0, 0])
    elif L == 12:
        good = np.arange(L) % 3
        flat = np.array([0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 0])
    else:
        raise ValueError("use 9 or 12 for matched cohorts")
    if schedule == "coded":
        return good
    if schedule == "aligned":
        return flat
    rng = np.random.default_rng(schedule)
    result = good.copy()
    B = roles(L)[:L]
    for part in (B, ~B):
        result[part] = rng.permutation(result[part])
    return result


def assignment(L, schedule):
    i, j = np.indices((L, L))
    return ((i + offsets(L, schedule)[j]) % 3).ravel()


def profiles(t):
    """Strict monotonicity comes from the first term. The last ensures clearance."""
    t = np.asarray(t, dtype=float)[..., None]
    local = (t - 0.10 - 0.23 * np.arange(3)) / 0.235
    return (
        0.15 * smooth(t)
        + 0.70 * smooth(np.clip(local, 0, 1))
        + 0.15 * smooth(np.clip((t - 0.82) / 0.18, 0, 1))
    )


def reference(L, schedule, steps):
    t = np.arange(steps + 1) / steps
    q = profiles(t)[:, assignment(L, schedule)]
    b = roles(L)
    return np.vstack([np.where(b, q, 1.0), np.where(b, 1.0, q[-2::-1])])


def fit(old, X, Y):
    """Same sparse regularized linear estimator for all schedules.
    NaN rows carry no equations. Features use every measured neighbor position."""
    n = len(old)
    u, v = np.array(grid(int(n**0.5))[1]).T
    known = old[u, v] < 0
    u, v = u[known], v[known]
    k, i = np.nonzero(np.isfinite(Y))
    observed = np.full_like(Y, -1, dtype=int)
    observed[k, i] = np.arange(len(k))
    row = observed[:, np.r_[u, v]]
    col = np.broadcast_to(n + np.tile(np.arange(len(u)), 2), row.shape)
    h = X[:, u] - X[:, v]
    vals = np.column_stack((h, -h))
    keep = row >= 0
    A = coo_matrix(
        (
            np.r_[X[k, i], vals[keep]],
            (np.r_[observed[k, i], row[keep]], np.r_[i, col[keep]]),
        ),
        shape=(len(i), n + len(u)),
    ).tocsr()
    rhs = (Y - X @ old.T)[k, i]
    # Prior scales in N/m. This is fixed before comparing trajectories.
    reg = np.r_[np.full(n, 1 / 45**2), np.full(len(u), 1 / 80**2)]
    delta = spsolve((A.T @ A + diags(reg)).tocsc(), A.T @ rhs)
    anchors = np.maximum(1.0, old.sum(1) + delta[:n])
    links = np.maximum(0.0, -old[u, v] + delta[n:])
    out = np.diag(anchors + np.bincount(np.r_[u, v], np.tile(links, 2), minlength=n))
    out[u, v] = out[v, u] = -links
    return out
