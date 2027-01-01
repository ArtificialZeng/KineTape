"""First-use controller. NumPy and SciPy only. All lengths in metres."""

from functools import lru_cache
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation


def observe(raw):
    q, att, a = raw
    R = Rotation.from_quat(att, scalar_first=True).as_matrix()
    b = np.linalg.solve(R.sum(0), np.einsum("tij,tj->i", R, a))
    d = (
        (len(a) - 0.5 - np.arange(len(a)))
        @ np.einsum("tij,tj->ti", R, a - b)
        * 0.002**2
    )
    return q, R[0], R[-1], d


def local(raw):
    _q, S, E, d = observe(raw)
    return E.T @ d, E.T @ S - np.eye(3)


def balance(empty, loaded):
    V, H = map(np.vstack, zip(*empty))
    Y, F = map(np.vstack, zip(*loaded))
    L = np.column_stack((V.ravel(), F, -H))
    b = Y.ravel()
    x, _, rank, s = np.linalg.lstsq(L, b, rcond=1.0e-9)
    err = np.linalg.norm(L @ x - b)
    return x, rank, s[-1], err, L


def hinge(u, v, angle):
    # c(q) - c(0) = sin(q) h + (1-cos(q)) k
    h = (u - v) / (2 * np.sin(angle))
    k = (u + v) / (2 * (1 - np.cos(angle)))
    w = np.cross(h, k)
    w /= np.maximum(np.linalg.norm(w, axis=-1, keepdims=True), 1.0e-15)
    return h, k, w


@lru_cache(None)
def trees(n):
    """Cache all rooted labeled trees with the fixed base at n."""
    labels = np.arange(n + 1)
    codes = np.array(list(product(range(n + 1), repeat=n - 1)), dtype=int)
    edges = np.full((len(codes), n + 1), n)
    row = np.arange(len(codes))
    counts = (codes[:, :, None] == labels).sum(1)
    # Append the base so that the final leaf also points to its parent.
    for node in np.column_stack((codes, np.full(len(codes), n))).T:
        leaf = np.argmax(counts[:, :n] == 0, axis=1)
        edges[row, leaf] = node
        counts[row, leaf] = -1
        counts[row, node] -= 1
    parent = edges[:, :n]
    paths = np.broadcast_to(np.arange(n), parent.shape)
    ids = np.zeros_like(paths)
    levels = []
    for _ in range(n):
        paths = edges[row[:, None], paths]
        pairs, ids = np.unique(ids * (n + 1) + paths, return_inverse=True)
        levels.append((pairs // (n + 1), pairs % (n + 1)))
        ids = ids.reshape(paths.shape)
    return np.where(parent == n, -1, parent), levels, ids


def infer_tree(Q, Y, h, k, w):
    P, levels, idx = trees(len(h))
    # Compute the ancestor rotations once per distinct path, for each pose.
    losses = np.zeros(len(P))
    for q, y in zip(Q, Y):
        R = np.vstack(
            (Rotation.from_rotvec(q[:, None] * w).as_matrix(), np.eye(3)[None])
        )
        # Paths were built from the leaf upward.
        T = np.eye(3)[None]
        for prev, j in levels:
            T = R[j] @ T[prev]
        delta = np.sin(q[:, None]) * h + (1 - np.cos(q[:, None])) * k
        pred = sum(T[idx[:, i]] @ d for i, d in enumerate(delta))
        losses += np.sum((pred - y) ** 2, 1)
    chosen = losses.argmin()
    return (
        P[chosen],
        np.sqrt(losses[chosen] / len(Q)),
        np.sqrt(np.partition(losses, 1)[1] / len(Q)),
    )


def com(q, parent, h, k, w):
    R = Rotation.from_rotvec(q[:, None] * w).as_matrix()
    delta = np.sin(q[:, None]) * h + (1 - np.cos(q[:, None])) * k
    for j, a in enumerate(parent):
        while a >= 0:
            delta[j] = R[a] @ delta[j]
            a = parent[a]
    return delta.sum(0)


def cargo(d, R, c, delta, theta):
    """World motion in the start frame. No attachment, cargo pose or path."""
    return (1 - theta) / theta * (c - d - R @ (c + delta))


def learn(n, move, latch):
    z = np.zeros(n)
    rng = np.random.default_rng(349)
    poses = rng.uniform(-0.79, 0.79, (8, n))

    def visit(q):
        rec = local(move(q))
        move(z)
        return rec

    half = 0.76
    single = [visit(q) for q in np.vstack((np.eye(n), -np.eye(n))) * half]
    empty = [visit(q) for q in poses]
    latch()
    loaded = []
    history = []
    out = {"history": history, "status": "mass"}
    for i, q in enumerate(poses):
        loaded.append(visit(q))
        x, rank, s, err, _L = balance(empty[: i + 1], loaded)
        a = x[0]
        history.append([i + 1, 1 - a, int(rank), s, err])
        if rank == 7 and 0.04 < 1 - a < 0.7 and s > 0.009:
            break
    if rank != 7 or not (0.04 < 1 - a < 0.70) or s < 0.0005:
        return out
    theta = 1 - a
    c = x[4:] / a
    p = (x[1:4] - x[4:]) / theta
    delta = np.array([H @ c - y for y, H in single])
    h, k, w = hinge(delta[:n], delta[n:], half)
    Y = np.array([H @ c - y for y, H in empty])
    par, fit, second = infer_tree(poses, Y, h, k, w)
    out.update(
        theta=theta, c=c, p=p, axis=w, parent=par, fit=fit, second=second, status="path"
    )
    latch()
    radius = 0.14
    probes = []
    total = z[:3].copy()
    start = None
    for q in np.vstack((np.eye(n), -np.eye(n))) * radius:
        actual, S, E, d = observe(move(q))
        R = S.T @ E
        v = cargo(S.T @ d, R, c, com(actual, par, h, k, w), theta)
        rel = R.T @ (v - S.T @ d + p) - p
        probes.append((v, rel))
        if start is None:
            start = S
        total += start.T @ (d + observe(move(z))[-1])
    v, rel = map(np.array, zip(*probes))
    J = (v[:n] - v[n:]).T / (2 * np.sin(radius))
    mag = np.linalg.norm(rel[:n] - rel[n:], axis=1) / (2 * np.sin(radius))
    path = mag > 0.012
    keys = [j for j in range(n) if path[j] and j not in par[path]]
    out.update(
        path=path,
        mag=mag,
        holder=keys[0] if len(keys) == 1 else -1,
        J=J,
        status="budget",
    )
    q = z.copy()
    # Closed excursions are one joint at a time, but the PD transients
    # can still leave the system slightly rotated.
    b = (rel[:n] - rel[n:]) / (2 * np.sin(radius))
    b[~path] = 0.0
    k2 = np.cross(w, b)
    out.update(h=h, k=k, b=b, k2=k2, start=start, total=total)
    return out


def deliver(model, goal, move, rigid=False):
    if "J" not in model:
        return {"status": "mass", "trace": []}
    par, h, k, w, b, k2, p, c, theta, start, total, J = (
        model[j]
        for j in (
            "parent",
            "h",
            "k",
            "axis",
            "b",
            "k2",
            "p",
            "c",
            "theta",
            "start",
            "total",
            "J",
        )
    )
    n = len(par)
    z = np.zeros(n)
    q = z.copy()
    v = z[:3].copy()
    out = {"status": "budget"}
    trace = []
    out["trace"] = trace
    for i in range(10):
        free = np.ones(n, bool)
        dq = z.copy()
        for _ in range(n):
            if not free.any():
                break
            dq[free] = np.linalg.lstsq(
                J[:, free], goal - v - J[:, ~free] @ dq[~free], rcond=0.008
            )[0]
            blocked = free & (abs(q + dq) > 0.82) & (abs(q) > 0.76)
            if not blocked.any():
                break
            dq[blocked] = np.clip(q[blocked] + dq[blocked], -0.82, 0.82) - q[blocked]
            free[blocked] = False
        dq *= min(1.0, 0.26 / max(1.0e-12, np.max(abs(dq))))
        cmd = np.clip(q + dq, -0.83, 0.83)
        actual, _S, E, d = observe(move(cmd))
        total = total + start.T @ d
        R = start.T @ E
        observed = cargo(total, R, c, com(actual, par, h, k, w), theta)
        attached = total + R @ (p + com(actual, par, b, k2, w)) - p
        new = attached if rigid else observed
        # Approximate free-base response, then update only the direction used.
        dq = actual - q
        if i:
            J = J + np.outer(new - v - J @ dq, dq) / max(dq @ dq, 1.0e-10)
        q, v = actual, new
        e = np.linalg.norm(goal - v)
        trace.append((cmd, v, e, observed, attached))
        if e < 0.00055:
            out["status"] = "stop"
            break
    return out
