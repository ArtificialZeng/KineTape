"""Estimate a spatial transmission and choose the next load direction."""

from itertools import permutations

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

NOISE = 0.00032
AXIS = 0.0042


def normalized(c):
    return c / np.linalg.norm(c, axis=1)[:, None]


def fit(c, first, H, Y):
    """Jointly infer output axes and a shared lever, in whitened coordinates."""
    n = len(c)
    B = normalized(c)
    factors = np.array([AXIS * np.eye(3) + (0.22 - AXIS) * np.outer(b, b) for b in B])
    scale = 9.81 * first.mass
    lever0 = np.r_[first.local, 0.015]
    std = np.r_[0.00035, 0.00035, 0.010]
    active = np.max(abs(Y), axis=0) > 0.0009
    H, Y = np.asarray(H), np.asarray(Y)

    def state(z):
        r = lever0 + z[:3] * std
        W = 0.91 * B + np.einsum("iab,ib->ia", factors, z[3:].reshape(n, 3))
        return r, W

    def jac(r, W, h):
        M = np.cross(r, h) * scale
        L = np.zeros((n, 3 + 3 * n))
        L[:, :3] = np.cross(h, W) * scale * std
        L[np.arange(n)[:, None], 3 + np.arange(n)[:, None] * 3 + np.arange(3)] = (
            factors @ M
        )
        return L / NOISE

    def fun(z):
        r, W = state(z)
        return np.r_[z, ((np.cross(r, H) @ W.T * scale - Y)[:, active] / NOISE).ravel()]

    def J(z):
        r, W = state(z)
        return np.vstack([np.eye(len(z))] + [jac(r, W, h)[active] for h in H])

    z = least_squares(fun, np.zeros(3 + 3 * n), jac=J, method="lm", max_nfev=20).x
    r, W = state(z)
    info = J(z).T @ J(z)
    return W, r, active, factors, info, lambda h: jac(r, W, h)


def frame(w, x):
    R = np.eye(3)
    axes = []
    for axis, q in zip(w, x, strict=True):
        axes.append(R @ axis)
        R = R @ Rotation.from_rotvec(axis * q).as_matrix()
    return R, np.array(axes).T


def log(R):
    return Rotation.from_matrix(R).as_rotvec()


def plan(w, turn, linear=False):
    target = Rotation.from_rotvec([0.0, 0.0, turn]).as_matrix()
    x = np.zeros(len(w))
    for _ in range(1 if linear else 16):
        R, J = frame(w, x)
        delta = log(target @ R.T)
        if np.linalg.norm(delta) < 1.0e-7:
            break
        x += np.linalg.pinv(J, rcond=0.085) @ delta
        if max(abs(x)) > 1.5:
            break
    return x


def choose(c, first, turn, obs):
    H, Y = map(np.array, zip(*obs, strict=True))
    W, r, active, factors, info, _jac = fit(c, first, H, Y)
    g = np.linalg.norm(W, axis=1)
    D = np.linalg.norm(c, axis=1) / g
    ids = np.flatnonzero(active)
    ids = ids[np.argsort(-D[ids])]
    d = {"active": active, "W": W, "lever": r, "order": ids, "D": D}
    q = np.zeros(len(c))
    if len(ids):
        q[ids] = plan(W[ids], turn)
    cov = np.linalg.inv(info)
    # Marginal gain uncertainty from the local least-squares fit.
    F = np.zeros((len(c), len(c) * 3 + 3))
    for k, w in enumerate(W):
        F[k, 3 * k + 3 : 3 * k + 6] = (w / g[k]) @ factors[k]
    sig = np.sqrt(np.diag(F @ cov @ F.T))
    target = Rotation.from_rotvec([0.0, 0.0, turn]).as_matrix()
    R = frame(W[ids], q[ids])[0]
    residual = np.linalg.norm(log(target @ R.T))
    # Remaining precedence relations from estimated subtree inertia intervals.
    width = 0.018 + 2 * sig / g
    low = D / (1 + width)
    high = D / np.maximum(0.1, 1 - width)
    choices = 0
    worst = residual
    for order in permutations(map(int, ids)):
        if any(low[j] > high[i] for k, i in enumerate(order) for j in order[k + 1 :]):
            continue
        choices += 1
        o = list(order)
        other = frame(W[o], q[o])[0]
        worst = max(worst, np.linalg.norm(log(target @ other.T)))
    risk = worst + 2 * np.linalg.norm(q * np.hypot(sig, AXIS))
    moment = 9.81 * first.mass * np.cross(r, H)
    projected = abs(moment @ normalized(c).T)
    hidden = np.any(
        (~active)
        & np.all(
            projected < 0.004 + 0.024 * np.linalg.norm(moment, axis=1)[:, None], axis=0
        )
    )
    enough = (
        not hidden
        and risk <= 0.026
        and max(abs(q)) <= 1
        and np.all(abs(g[ids] - 0.915) < 0.30)
    )
    d.update(
        q=q,
        sig=sig,
        risk=risk,
        residual=residual,
        worst=worst,
        choices=choices,
        hidden=hidden,
        enough=enough,
    )
    return d


def tilt(c, first, obs, decision):
    H, Y = map(np.array, zip(*obs, strict=True))
    W, _r, active, factors, info, jac = fit(c, first, H, Y)
    # Only for choosing the next inclination, consider hypothetical hidden drives.
    for h in H:
        L = jac(h)[~active]
        info += L.T @ L
    F = np.zeros((len(c), len(c) * 3 + 3))
    for k, w in enumerate(W):
        F[k, 3 * k + 3 : 3 * k + 6] = normalized(W)[k] @ factors[k]
    A = np.arange(64) * 2 * np.pi / 64
    proposals = np.column_stack([np.cos(A), np.sin(A)]) * (
        0.116 if len(obs) == 1 else 0.128
    )

    def score(up):
        L = jac(np.r_[up, np.sqrt(1 - up @ up)])
        std = np.sqrt(np.diag(F @ np.linalg.inv(info + L.T @ L) @ F.T))
        return np.linalg.norm(std * (0.2 + abs(decision["q"]) + 0.35 * (~active)))

    return min(proposals, key=score)


def blind(w, turn):
    """Minimize mean chordal error under a uniform distribution over orders."""
    target = Rotation.from_rotvec([0.0, 0.0, turn]).as_matrix()
    orders = np.array(list(permutations(range(len(w)))))

    def residual(x):
        rotations = Rotation.from_rotvec(w * x[:, None]).as_matrix()
        state = np.eye(3)
        for column in orders.T:
            state = state @ rotations[column]
        return (state - target).ravel()

    x = np.clip(plan(w, turn, linear=True), -1.0, 1.0)
    return least_squares(residual, x, bounds=(-1.0, 1.0), max_nfev=24).x
