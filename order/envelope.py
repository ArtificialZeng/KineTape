"""What does an unresolved order change, with the same port twists?

Conditional on the support, derivatives' error budget and geometry. This
diagnostic does not replace the empirical acceptance rule of the study.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from tare.goal import LEAD, TIP

from .peel import bounds, costs, peel


def thresholds(D, ids):
    """Entry i,j is the least possible violation if ids[i] precedes ids[j]."""
    n = len(ids)
    if n < 2:
        raise ValueError("at least two distinct ports")
    if len(set(ids)) != n:
        raise ValueError("duplicate port")
    floor = bounds(peel(D, ids)[1])[0]
    C = np.full((n, n), np.inf)
    for j in range(n):
        remaining = list(range(n))
        level = floor
        while len(remaining) > 1:
            scores = costs(D, [ids[t] for t in remaining])
            k = min(
                (k for k, t in enumerate(remaining) if t != j), key=scores.__getitem__
            )
            level = max(level, scores[k])
            C[remaining.pop(k), j] = level
    return C


def ambiguous(C, eps):
    if eps < np.min(C) or not np.isfinite(eps):
        raise ValueError("need a feasible finite error budget")
    return np.argwhere(np.triu((C <= eps) & (C.T <= eps), 1))


def factors(W, P, q, dq):
    """Rigid transform and time derivative of every screw at q."""
    rotvec = W * q[:, None]
    theta = np.linalg.norm(rotvec, axis=1)
    R = Rotation.from_rotvec(rotvec).as_matrix()
    b = 0.5 * np.sinc(0.5 * theta / np.pi) ** 2
    c = np.where(
        theta < 1e-4,
        1 / 6 - theta**2 / 120,
        (1 - np.sinc(theta / np.pi)) / np.maximum(1e-18, theta**2),
    )
    z = np.cross(rotvec, P)
    t = q[:, None] * (P + b[:, None] * z + c[:, None] * np.cross(rotvec, z))
    w = W * dq[:, None]
    dR = np.cross(w[:, None, :], R.transpose(0, 2, 1)).transpose(0, 2, 1)
    dt = np.cross(w, t) + P * dq[:, None]
    return R, t, dR, dt


def changes(factors_at_q, pairs):
    """Bounds on cargo position, rotation and velocity for each adjacent swap."""
    R, t, F, u = factors_at_q
    norm = lambda x: np.linalg.norm(x, axis=-1)
    omega = np.linalg.norm(F, axis=(1, 2)) / np.sqrt(2)
    result = []
    for i, j in pairs:
        other = (np.arange(len(t)) != i) & (np.arange(len(t)) != j)
        l = norm(t[other]).sum()
        w = omega[other].sum()
        v = norm(u[other]).sum() + w * l
        r = R[i] @ R[j]
        s = R[j] @ R[i]
        dr = F[i] @ R[j] + R[i] @ F[j] - F[j] @ R[i] - R[j] @ F[i]
        a = t[i] + R[i] @ t[j] - t[j] - R[j] @ t[i]
        da = u[i] + F[i] @ t[j] + R[i] @ u[j] - u[j] - F[j] @ t[i] - R[j] @ u[i]
        e = np.linalg.norm(r - s, 2)
        dx = norm(a) + e * l
        dv = w * dx + norm(da) + np.linalg.norm(dr, 2) * l + e * v
        result.append([dx, Rotation.from_matrix(r @ s.T).magnitude(), dv])
    return np.array(result).reshape(-1, 3)


def allowance(W, P, pairs, q, start, dq):
    """Extra meters and radians in transfer residual. All arrays in one port order."""
    a = changes(factors(W, P, start, dq), pairs)
    b = changes(factors(W, P, q, np.zeros_like(q)), pairs)
    return a[:, :2] + b[:, :2] + a[:, 2:] * [LEAD, TIP]
