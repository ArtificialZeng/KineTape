"""Predict and compare entire families of locked effort readings."""

from itertools import permutations

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

from .infer import cross


def canonical(sequence, kind):
    out = []
    for x in sequence:
        j = len(out)
        if kind[x] == 1:
            while j and kind[out[j - 1]] == 1 and out[j - 1] > x:
                j -= 1
        out.insert(j, x)
    return tuple(out)


def family(model):
    return np.array(
        sorted({canonical(p, model.kind) for p in permutations(model.active)})
    )


def transforms(w, q):
    """Rotation and integral of rotation per motor in the common reference frame."""
    W = np.array([cross(t) for t in w])
    angle = q * np.linalg.norm(w, axis=1)
    A = (q * np.sinc(angle / np.pi))[:, None, None]
    B = (0.5 * q * q * np.sinc(0.5 * angle / np.pi) ** 2)[:, None, None]
    C = q**3 * np.where(
        abs(angle) < 0.001,
        1 / 6 - angle**2 / 120,
        (1 - np.sinc(angle / np.pi)) / np.maximum(angle**2, 1.0e-20),
    )
    return (
        np.eye(3) + A * W + B * (W @ W),
        q[:, None, None] * np.eye(3) + B * W + C[:, None, None] * (W @ W),
    )


def gradients(model, orders, q):
    """For each possible order, all port derivatives of the loaded first moment."""
    R, L = transforms(model.W, q)
    l = model.l
    s = L @ l[:, :, None]
    w = np.array([cross(t) for t in model.W])
    suffix = np.zeros((len(orders), 3, 1))
    # Accumulate the suffix and propagate each gradient to the base.
    local = []
    for ids in orders.T[::-1]:
        tail = R[ids] @ suffix
        local.append(R[ids] @ l[ids, :, None] + w[ids] @ tail)
        suffix = s[ids] + tail
    out = np.zeros((len(orders), len(l), 3))
    P = np.eye(3)
    for ids, g in zip(orders.T, reversed(local), strict=True):
        out[np.arange(len(orders)), ids] = (P @ g)[:, :, 0]
        P = P @ R[ids]
    return out


def predict(model, orders, q, up):
    return (
        model.bias[model.active]
        + 9.81 * gradients(model, orders, q)[:, model.active] @ up
    )


def pose(model, order, q):
    R, L = transforms(model.W, q)
    pos = model.lever.copy()
    rot = np.eye(3)
    step = (L @ (model.V + np.cross(model.W, model.lever))[:, :, None])[:, :, 0]
    for j in order:
        pos += rot @ step[j]
        rot = rot @ R[j]
    return pos, rot


def diff(end, target):
    return np.r_[
        (end[0] - target[0]) / 0.15,
        Rotation.from_matrix(end[1] @ target[1].T).as_rotvec(),
    ]


def linear(model, target):
    a = model.active
    J = np.vstack(
        ((model.V + np.cross(model.W, model.lever))[a].T / 0.15, model.W[a].T)
    )
    d = diff(target, (model.lever, np.eye(3)))
    q = np.zeros(len(model.kind))
    q[a] = np.linalg.solve(J.T @ J + 0.0001 * np.eye(len(a)), J.T @ d)
    return q * min(1.0, 0.5 / max(abs(q).max(), 1.0e-15))


def solve(model, order, target, start):
    a = model.active

    def full(x):
        q = np.zeros(len(model.kind))
        q[a] = x
        return q

    def residual(x):
        return diff(pose(model, order, full(x)), target)

    result = least_squares(
        residual, start[a], bounds=(-0.6, 0.6), max_nfev=40, gtol=1.0e-9
    )
    return full(result.x), np.linalg.norm(result.fun)


def design(model, orders, target, start):
    """Require predicted progress for every candidate. Maximize worst pair gap."""
    a = model.active
    vertical = np.array([0.0, 0.0, 1.0])
    initial = np.linalg.norm(diff((model.lever, np.eye(3)), target))
    best = None
    rng = np.random.default_rng(9)
    for i in range(25):
        q = 0.46 * start
        up = vertical.copy()
        if i:
            q[a] = np.clip(q[a] + rng.uniform(-0.058, 0.058, len(a)), -0.26, 0.26)
            up[:2] = rng.uniform(-1.0, 1.0, 2)
            up /= np.linalg.norm(up)
        signatures = predict(model, orders, q, up)
        gap = pdist(signatures).min()
        if best is not None and gap <= best[0]:
            continue
        if all(
            np.linalg.norm(diff(pose(model, p, q), target)) < 0.995 * initial
            for p in orders
        ):
            best = (gap, q, up)
    if best is None:
        return None
    return best
