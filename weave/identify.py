"""Continuous identification from shape and inertial histories."""

import numpy as np
from scipy.spatial.transform import Rotation

DT = 0.002


def sweep(seed, n, size=2000, amplitude=0.33, rate=5):
    rng = np.random.default_rng(seed)
    t = np.arange(size) * DT
    u = np.zeros((size, n))
    for _ in range(14):
        u += np.sin(
            2 * np.pi * rng.uniform(0.5, rate, (1, n)) * t[:, None]
            + rng.random((1, n)) * 6.28
        )
    envelope = np.sin(np.clip(np.minimum(t, t[-1] - t) / 0.25, 0, 1) * np.pi / 2) ** 2
    u *= envelope[:, None]
    return np.vstack((amplitude * u / np.max(abs(u), axis=0), np.zeros((450, n))))


def tare(raw):
    _, att, a = raw
    R = Rotation.from_quat(att, scalar_first=True).as_matrix()
    return np.linalg.solve(R.sum(0), np.einsum("tij,tj->i", R, a))


def record(raw, bias=None):
    q, att, a = raw
    R = Rotation.from_quat(att, scalar_first=True).as_matrix()
    R = R[0].T @ R
    if bias is None:
        bias = np.linalg.solve(R.sum(0), np.einsum("tij,tj->i", R, a))
    acc = np.einsum("tij,tj->ti", R, a - bias)
    v = DT * np.cumsum(acc, axis=0)
    d = np.vstack((np.zeros(3), DT * (np.cumsum(v[:-1], axis=0) - 0.5 * v[:-1])))
    return q, R, d


def dd(x, stride=23):
    k = stride
    return (x[2 * k :] - 2 * x[k:-k] + x[: -2 * k])[::3]


def solve(q, R, d, poly):
    A = dd(R[:, :, None, :] * poly[:, None, :, None]).reshape(-1, poly.shape[1] * 3)
    ans = np.linalg.lstsq(A, -dd(d).ravel(), rcond=None)[0].reshape(-1, 3)
    return ans, np.std(dd(d).ravel() + A @ ans.ravel())


def fit(raw):
    q, R, d = record(raw)
    n = q.shape[1]
    i, j = np.triu_indices(n, 1)
    poly = np.column_stack(
        (np.ones(len(q)), np.sin(q), 1 - np.cos(q), np.sin(q[:, i]) * np.sin(q[:, j]))
    )
    ans, _err = solve(q, R, d, poly)
    c = ans[0]
    h = ans[1 : n + 1]
    k = ans[n + 1 : 2 * n + 1]
    w = np.cross(h, k)
    w /= np.linalg.norm(w, axis=1, keepdims=True)
    target = ans[2 * n + 1 :]
    opt = np.stack((np.zeros_like(target), np.cross(w[i], h[j]), np.cross(w[j], h[i])))
    costs = np.linalg.norm(opt - target, axis=2)
    return c, h, w, costs


def tree(A):
    reach = A.copy()
    for _ in range(len(A)):
        if np.any(np.diag(reach)):
            return None
        reach |= reach @ reach
    if not np.array_equal(reach, A):
        return None
    direct = A & ~(A @ A)
    if direct.sum(0).max() > 1:
        return None
    return np.where(direct.any(0), np.argmax(direct, axis=0), -1)


def skew(x):
    a, b, c = np.moveaxis(x, -1, 0)
    z = np.zeros_like(a)
    return np.stack((z, -c, b, c, z, -a, -b, a, z), axis=-1).reshape(x.shape + (3,))


def matvec(m, x):
    return (m @ x[..., None])[..., 0]


def forward(q, parent, h, w, R=None, c=None):
    """Local center increment or rotated center and its full Jacobian if c is given."""
    n = len(parent)
    S = np.sin(q)
    C = 1 - np.cos(q)
    X = skew(w)
    B = np.eye(3) + S[:, :, None, None] * X + C[:, :, None, None] * (X @ X)
    u = S[:, :, None] * h + C[:, :, None] * np.cross(w, h)
    children = [np.flatnonzero(parent == j) for j in range(n)]
    if R is None:
        R = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    jac = np.zeros((len(q), 3, 4 * n + 3))
    jac[:, :, :3] = R

    def dfs(j, orient):
        a = np.zeros((len(q), 3))
        for child in children[j]:
            a += dfs(child, orient @ B[:, j])
        v = u[:, j] + matvec(B[:, j], a)
        jac[:, :, 3 + 4 * j : 6 + 4 * j] = orient @ (B[:, j] @ skew(a) - skew(v))
        jac[:, :, 6 + 4 * j] = matvec(orient, u[:, j])
        return v

    delta = sum(dfs(j, R) for j in np.flatnonzero(parent < 0))
    if c is None:
        return delta
    return matvec(R, delta + c), jac


def improve(raw, parent, c, h, w, iters=7):
    q, R, d = record(raw)
    h = h - (w * h).sum(1, keepdims=True) * w
    for _ in range(iters):
        change, jac = forward(q, parent, h, w, R, c)
        residual = dd(change - c + d)
        A = dd(jac).reshape(-1, jac.shape[2])
        dx = np.linalg.lstsq(A, -residual.ravel(), rcond=None)[0]
        c = c + dx[:3]
        x = dx[3:].reshape(-1, 4)
        rot = Rotation.from_rotvec(x[:, :3])
        h = rot.apply(h) * np.clip(1 + x[:, 3:4], 0.2, 2.0)
        w = rot.apply(w)
        if np.max(abs(dx)) < 1.0e-7:
            break
    return c, h, w, np.std(residual)


def neighbors(costs, n, limit=5):
    """Try the cheapest local edits of inconsistent pair labels."""
    i, j = np.triu_indices(n, 1)
    rank = costs.argsort(axis=0)
    base = rank[0]
    rows = np.arange(len(i))
    low = costs[base, rows]
    score = (costs - low) / (1.0e-7 + np.max(costs, axis=0))
    choices = sorted(
        (score[a, b], b, a) for b in rows for a in range(3) if a != base[b]
    )[:12]
    options = [(0.0, [])] + [(s, [(b, a)]) for s, b, a in choices]
    for m, (s, b, a) in enumerate(choices):
        for t, d, c in choices[:m]:
            if d != b:
                options.append((s + t, [(b, a), (d, c)]))
    count = 0
    for _, edits in sorted(options):
        labels = base.copy()
        for b, a in edits:
            labels[b] = a
        A = np.zeros((n, n), bool)
        A[i, j] = labels == 1
        A[j, i] = labels == 2
        P = tree(A)
        if P is not None:
            yield P
            count += 1
            if count >= limit:
                break
