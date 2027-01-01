"""Plan only with fitted twists, an order ambiguity budget and pickup observations."""

from itertools import islice

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from tare.goal import ANGLE, LEAD, TIP, TOL

from .envelope import ambiguous, factors, thresholds
from .peel import costs, violation

LIMIT = 64


def completions(D, ids, eps, prefix=()):
    if not ids:
        yield prefix
        return
    for k, v in enumerate(costs(D, ids)):
        if v <= eps:
            yield from completions(D, ids[:k] + ids[k + 1 :], eps, (*prefix, ids[k]))


def choices(n, pairs):
    # Maximal independent sets of the ambiguity graph.
    adj = [set() for _ in range(n)]
    for i, j in pairs:
        adj[i].add(j)
        adj[j].add(i)
    for mask in range(1 << n):
        active = {i for i in range(n) if (mask >> i) & 1}
        if len(active) >= 6 and all(
            bool(adj[i] & active) == (i not in active) for i in range(n)
        ):
            yield sorted(active)


def product(data, p):
    R, t, dR, dt = data
    Q, L = np.eye(3), np.zeros((3, 3))
    x, v = np.zeros((2, 3))
    for j in p:
        x += Q @ t[j]
        v += Q @ dt[j] + L @ t[j]
        L = L @ R[j] + Q @ dR[j]
        Q = Q @ R[j]
    return x, Q, v


def destinations(W, P, start, dq, H, z, paths):
    data = factors(W, P, start, dq)
    points, rotations = [], []
    for path in paths:
        x, Q, v = product(data, path)
        points.append(x + H * z + LEAD * v)
        rotations.append(Rotation.from_rotvec(TIP * np.cross(z, v)).as_matrix() @ Q)
    return np.array(points), np.array(rotations)


def score(W, P, q, paths, target):
    data = factors(W, P, q, np.zeros_like(q))
    pos, rot, _ = zip(*(product(data, path) for path in paths), strict=True)
    mm = np.linalg.norm(pos - target[0], axis=1) * 1000.0
    rad = Rotation.from_matrix(np.array(rot) @ target[1].transpose(0, 2, 1)).magnitude()
    return {
        "mm": float(mm.max()),
        "deg": float(np.rad2deg(rad.max())),
        "cost": float(max(mm.max() / (1000 * TOL), rad.max() / ANGLE)),
        "norm": float(np.linalg.norm(q)),
    }


def inverse(W, P, active, target):
    w, p = W[active], P[active]
    m = len(active)
    x = target[0].mean(axis=0)
    Q = Rotation.from_matrix(target[1]).mean()
    X = np.r_[x, Q.as_rotvec()]
    first = np.clip(np.linalg.pinv(np.vstack([p.T, w.T])) @ X, -0.48, 0.48)

    def residual(q):
        y, S, _ = product(factors(w, p, q, np.zeros(m)), range(m))
        return np.r_[
            y - x,
            0.13 * Rotation.from_matrix(S @ Q.as_matrix().T).as_rotvec(),
            0.00035 * (q - first),
        ]

    out = np.zeros(len(W))
    out[active] = least_squares(
        residual, first, bounds=(-0.5, 0.5), max_nfev=42, gtol=1e-10
    ).x
    return out


def plan(D, W, P, z, slides, start, dq, H, q):
    n = len(W)
    ids = list(range(n))
    C = thresholds(D, ids)
    rev = [(C[j, i], i, j) for i in ids for j in ids[i + 1 :]]
    test = [v for v, i, j in rev if not (slides[i] and slides[j])]
    eps = max(violation(D, ids), min(test) if test else min(rev)[0])
    pairs = ambiguous(C, eps)
    paths = list(islice(completions(D, ids, eps), LIMIT + 1))
    row = {"eps": float(eps), "orders": len(paths), "pairs": pairs.tolist()}
    if len(paths) > LIMIT:
        row["stop"] = "overflow"
        return row, None
    target = destinations(W, P, start, dq, H, z, paths)
    base = score(W, P, q, paths, target)
    row["base"] = base
    if base["cost"] <= 1.0:
        row["stop"] = "direct"
        return row, q
    candidates = []
    for active in choices(n, pairs):
        y = inverse(W, P, active, target)
        outcome = score(W, P, y, paths, target)
        candidates.append((outcome, active, y))
    row.update(stop="refuse", candidates=len(candidates))
    if candidates:
        best, active, y = min(candidates, key=lambda c: (c[0]["cost"], c[0]["norm"]))
        row.update(best=best, active=active)
        if best["cost"] <= 1.0:
            row["stop"] = "reroute"
            return row, y
    return row, None
