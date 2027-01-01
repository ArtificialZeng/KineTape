"""Choose a tree by the measured mixed center response."""

from itertools import combinations

import numpy as np

from weave.identify import improve, neighbors, record, solve, sweep, tare


def fit(raw):
    q, R, d = record(raw)
    n = q.shape[1]
    i, j = np.triu_indices(n, 1)
    a, b, k = np.array(list(combinations(range(n), 3))).T
    S, C = np.sin(q), 1 - np.cos(q)
    poly = np.column_stack(
        (
            np.ones(len(q)),
            S,
            C,
            S[:, i] * S[:, j],
            S[:, i] * C[:, j],
            C[:, i] * S[:, j],
            S[:, a] * S[:, b] * S[:, k],
        )
    )
    ans, _ = solve(q, R, d, poly)
    c = ans[0]
    h = ans[1 : n + 1]
    w = np.cross(h, ans[n + 1 : 2 * n + 1])
    w /= np.linalg.norm(w, axis=1, keepdims=True)
    y = ans[2 * n + 1 : 2 * n + 1 + len(i)]
    estimates = np.stack((np.zeros_like(y), np.cross(w[i], h[j]), np.cross(w[j], h[i])))
    return c, h, w, np.linalg.norm(estimates - y, axis=2)


def linear_order(n, costs):
    i, j = np.triu_indices(n, 1)
    fees = np.zeros((n, n))
    fees[i, j] = costs[1] / np.maximum(costs.max(0), 1.0e-8)
    fees[j, i] = costs[2] / np.maximum(costs.max(0), 1.0e-8)
    rng = np.arange(n)
    # Exact minimum pair cost among serial candidates, subset DP.
    best = {0: [(0.0, [])]}
    for mask in range(1, 1 << n):
        entries = rng[(mask & (1 << rng)) != 0]
        best[mask] = sorted(
            (cost + fees[entries, j].sum(), path + [int(j)])
            for j in entries
            for cost, path in best[mask ^ (1 << j)]
        )[:6]
    for cost, path in best[(1 << n) - 1]:
        parent = np.full(n, -1)
        parent[path[1:]] = path[:-1]
        yield parent


def choose(raw):
    n = raw[0].shape[1]
    coarse = tuple(v[: length(n) + 290] for v in raw)
    c, h, w, costs = fit(coarse)
    best = None
    seen = set()
    serial = list(linear_order(n, costs))
    for P in [serial[0], *neighbors(costs, n), *serial[1:]]:
        if tuple(P) in seen:
            continue
        seen.add(tuple(P))
        cc, hh, ww, err = improve(coarse, P, c, h, w)
        if err > 8.0e-6:
            continue
        cc, hh, ww, err = improve(raw, P, cc, hh, ww, iters=5)
        if np.isfinite(err) and (best is None or err < best[-1]):
            best = (P, cc, hh, ww), tare(raw), err
        if err < 0.53e-6:
            break
    if best is not None and best[-1] < 6.0e-6:
        return best
    return None


def length(n):
    return max(1870, 46 * n * n)


def empty(n):
    return np.vstack(
        [
            sweep(1, n, size=length(n), amplitude=0.218)[:-160],
            sweep(12, n, size=1050, amplitude=0.48),
        ]
    )


def mounted(n):
    return sweep(71, n, size=1180, amplitude=0.37)
