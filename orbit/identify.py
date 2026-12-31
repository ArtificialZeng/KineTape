"""Peel an unknown hinge tree from shuffled point positions and port readings."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from stranger.sense import Body, Frame, Limits, norm

from .adjust import adjust


def candidates(parent, rot, t, clouds, free, q, motors, tol):
    # Pull all unassigned sightings into the candidate parent's home frame.
    x = [(c[f] - b) @ r for c, f, b, r in zip(clouds, free, t, rot, strict=True)]
    ix = np.indices(tuple(len(c) for c in x[:3])).reshape(3, -1)
    a, b, c = [p[i] for p, i in zip(x[:3], ix, strict=True)]
    u = b - a
    v = c - a
    area = np.cross(u, v)
    mag = norm(area)
    # Inscribed angles at c and b are half of the hinge excursions.
    first = 2 * np.arctan2(mag, np.sum(v * (v - u), axis=1))
    second = 2 * np.arctan2(mag, np.sum(u * (u - v), axis=1))
    good = np.flatnonzero((first < 1.25) & (second < 1.25) & (mag > 1e-15))
    if not len(good):
        return
    port = np.array(motors)
    q1, q2 = q[1:3, port]
    f = first[good, None] / abs(q1)
    g = second[good, None] / abs(q2)
    # Residual of the best fit of a common angular gain in length units.
    gain = (f * q1**2 + g * q2**2) / (q1**2 + q2**2)
    radius = norm(u[good]) / (2 * np.sin(first[good] * 0.5))
    mis = abs(f - g) * abs(q1 * q2) / np.hypot(q1, q2) * radius[:, None]
    h, k = np.where((gain >= 0.60) & (gain <= 1.40) & (mis <= tol))
    if not len(h):
        return
    l = good[h]
    m = port[k]
    scale = gain[h, k]
    direction = (
        area[l] / mag[l, None] * np.sign(q1[k] * q2[k] * (q2[k] - q1[k]))[:, None]
    )
    w = direction * scale[:, None]
    pivot = a[l] + 0.5 * (
        u[l] + np.cross(direction, u[l]) / np.tan(0.5 * scale * q1[k])[:, None]
    )
    ids = [free[j][z[l]] for j, z in enumerate(ix)]
    errors = mis[h, k] ** 2
    for j in range(3, len(x)):
        R = Rotation.from_rotvec(w * q[j, m, None]).as_matrix()
        pred = (R @ (a[l] - pivot)[..., None])[..., 0] + pivot
        dist = norm(pred[:, None] - x[j])
        nn = dist.argmin(axis=1)
        ids.append(free[j][nn])
        errors += dist[np.arange(len(m)), nn] ** 2
    for z in np.flatnonzero(errors <= tol**2 * len(x)):
        yield (
            float(errors[z]),
            parent,
            int(m[z]),
            np.array([idx[z] for idx in ids]),
            w[z],
            pivot[z],
        )


def single(coords, seen, w, pivot):
    # The pivot coordinate parallel to w has no effect. Pin it by one row.
    d = w / norm(w)

    def objective(x):
        r = Rotation.from_rotvec(coords[:, None] * x[:3])
        pred = r.apply(seen[0] - x[3:]) + x[3:]
        return np.r_[(pred - seen).ravel(), (x[3:] - pivot) @ d]

    sol = least_squares(objective, np.r_[w, pivot], method="lm", max_nfev=12)
    return sol.x[:3], sol.x[3:]


def discover(clouds, q, target, rho):
    q = np.asarray(q)
    views, n = q.shape
    if views < 3 or np.any(q[0] != 0.0) or np.any(q[1] * q[2] >= 0.0):
        raise ValueError("need excursions of opposite signs")
    if min(map(len, clouds)) < n:
        raise ValueError("missing link")
    free = [np.arange(len(c)) for c in clouds]
    motors = list(range(n))
    edges = []
    labels = []
    poses = [(np.tile(np.eye(3), (views, 1, 1)), np.zeros((views, 3)))]
    flaws = []
    tol = 2e-9 if rho == 0 else 0.012
    for j in range(1, n + 1):
        best = None
        for i, (r, t) in enumerate(poses):
            for item in candidates(i, r, t, clouds, free, q, motors, tol):
                if best is None or item[0] < best[0]:
                    best = item
        if best is None:
            raise ValueError("no compatible orbit")
        cost, i, m, ids, w, pivot = best
        r, t = poses[i]
        if rho:
            seen = np.array(
                [(c[h] - b) @ R for c, h, b, R in zip(clouds, ids, t, r, strict=True)]
            )
            w, pivot = single(q[:, m], seen, w, pivot)
        step = Rotation.from_rotvec(q[:, m, None] * w).as_matrix()
        poses.append((r @ step, t + r @ (pivot) - (r @ step) @ pivot))
        edges.append((i, j, m, "R", w, -np.cross(w, pivot), 0.0, 0.0))
        labels.append(ids)
        flaws.append(cost**0.5)
        free = [f[f != idx] for f, idx in zip(free, ids, strict=True)]
        motors.remove(m)
        if rho and j >= 2 and j < n:
            active = [e[2] for e in edges]
            local = [(*e[:2], k, *e[3:]) for k, e in enumerate(edges)]
            group = np.array(labels).T
            state = Frame(
                q[0, active],
                np.tile(np.eye(3), (j + 1, 1, 1)),
                np.vstack([np.zeros(3), clouds[0][group[0]]]),
                None,
            )
            current = Body(state, local, Limits(rho=0.0, alpha=0.0))
            aligned, _ = adjust(current, group, clouds, q[:, active])
            edges = [(*e[:2], active[k], *e[3:]) for k, e in enumerate(aligned.edges)]
            projected = [aligned.forward(z)[1:3] for z in q[:, active]]
            rotations, translations = map(np.array, zip(*projected, strict=True))
            poses = [(rotations[:, k], translations[:, k]) for k in range(j + 1)]

    ids = np.array(labels).T
    tips = np.flatnonzero(ids[0] == target)
    if len(tips) != 1:
        raise ValueError("target not recovered")
    home = Frame(
        q[0],
        np.tile(np.eye(3), (n + 1, 1, 1)),
        np.vstack([np.zeros(3), clouds[0][ids[0]]]),
        None,
    )
    body = Body(home, edges, Limits(rho=0.0, alpha=0.0))
    fit = 0.0
    if rho:
        body, fit = adjust(body, ids, clouds, q)
    return body, ids, int(tips[0] + 1), float(max(flaws)), fit
