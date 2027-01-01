"""Reconstruct geometry and vertical without any common force zero."""

import numpy as np
from scipy.optimize import least_squares

from plumb.algebra import Frame
from plumb.refine import basis
from plumb.tree import infer, related

from .goal import error


def translation_scale(w, u, K):
    i, j = np.triu_indices(len(w))
    H = np.cross(w[i], u[j])
    b, _, rank, s = np.linalg.lstsq(H, K[i, j], rcond=1.0e-8)
    return b, rank, s


def spin_guess(p, t, d):
    i, k = np.triu_indices(len(t), 1)
    w = t @ np.eye(9).reshape(9, 3, 3)
    a = np.cross(w[:, i], p[k]) - np.cross(w[:, k], p[i])
    C = np.eye(9).reshape(9, 3, 3)[[0, 1, 2, 4, 5, 8]]
    C = C + C.transpose(0, 2, 1)
    b = np.cross(t[i], t[k]) @ C
    A = np.zeros((15, *d.shape))
    A[:9, i, :, k] = np.swapaxes(a @ p.T, 0, 1)
    A[9:, i, :, k] = np.swapaxes(b @ t.T, 0, 1)
    H = (A + A.swapaxes(1, 2)).reshape(len(A), -1).T
    y = np.linalg.lstsq(H, d.ravel(), rcond=0.00001)[0][:9]
    return y.reshape(3, 3)


def fit_pose(g, d, K, order, tracking=None):
    e, V = np.linalg.eigh(g)
    if len(e) < 6 or e[-6] < 4.0e-6:
        raise ValueError("weak")
    X = V[:, -6:] * np.sqrt(e[-6:])
    return fit_factor(X, e, d, K, order, tracking)


def fit_factor(X, e, d, K, order, tracking):
    """Fit from a supplied six-column kinetic factor, which can have a null column."""
    i, k = np.triu_indices(len(X), 1)
    a, b = np.triu_indices(len(X))
    I = np.eye(3)
    F = np.eye(6)[:, 3:]
    R = np.eye(6)[:, :3]
    if tracking is not None:
        axis = np.linalg.lstsq(X, tracking, rcond=None)[0]
        axis /= np.linalg.norm(axis)
        axes = np.linalg.svd(F - np.outer(axis, axis @ F), full_matrices=False)[0]
        F = np.column_stack([axes[:, :2], axis])
        R = np.linalg.qr(F, mode="complete")[0][:, 3:]

    def unpack(x):
        M = x[:9].reshape(3, 3)
        p = X @ basis(F + R @ M)
        t = X @ basis(R - F @ M.T)
        y = x[9:18].reshape(3, 3)
        return p, t, t @ y, y

    def res(x):
        p, t, w, y = unpack(x)
        l = np.cross(w[i], p[k]) - np.cross(w[k], p[i])
        c = np.cross(w[i], w[k]) @ np.linalg.inv(y)
        h = np.zeros_like(d)
        h[i, :, k] = l @ p.T + c @ t.T
        curvature = np.cross(w[a], p[b]) @ x[-3:]
        inertia = (h + h.swapaxes(0, 1) - d).ravel()
        if tracking is not None:
            inertia = np.r_[inertia, 4.0 * (p @ x[-3:] - tracking)]
        return np.r_[inertia, 0.22 * (curvature - K[a, b])]

    init_y = spin_guess(X @ F, X @ R, d)
    u, s, v = np.linalg.svd(init_y)
    size = np.clip(s, 11.0, 28.0)

    def step(seed):
        x = np.r_[np.zeros(9), seed.ravel(), np.zeros(3)]
        p, _, w, _ = unpack(x)
        x[-3:] = translation_scale(w, p, K)[0]
        return least_squares(res, x, method="lm", max_nfev=50, ftol=1.0e-8)

    sol = step((u * size) @ v)
    # The rotational subspace has two handedness choices. A continuous chart
    # cannot pass through a singular angular map.
    if sol.cost > 2.0e-6 * len(order) ** 3 / 100 or np.linalg.norm(sol.x[9:18]) > 64.0:
        for alt in [-1, 1]:
            other = step(I * (alt * 16.0))
            if other.cost < sol.cost:
                sol = other

    def to_frame(x):
        p, _, w, y = unpack(x)
        scale = np.linalg.norm(x[-3:])
        yi = np.linalg.inv(y)
        _, rank, s = translation_scale(w, p, K)
        return Frame(
            w,
            p / scale,
            x[-3:] / scale,
            yi @ yi.T,
            scale**2,
            order,
            int(rank),
            int(rank),
            s[-1] / s[0],
            e,
        )

    return to_frame(sol.x), Sensitivity(sol, to_frame, d, K, tracking)


class Sensitivity:
    def __init__(self, sol, to_frame, d, K, tracking=None):
        self.tracking = tracking
        self.sol = sol
        self.to_frame = to_frame
        self.K = K
        self.rms = np.sqrt(np.mean(sol.fun[: d.size] ** 2))

    def evaluate(self, q, q0, dq, height):
        sol = self.sol
        f = self.to_frame(sol.x)
        a, b = np.triu_indices(len(f.W))
        H = np.cross(f.W[a], f.P[b]) * np.sqrt(f.mass)
        sigma = np.linalg.norm(H @ (np.sqrt(f.mass) * f.up) - self.K[a, b]) / np.sqrt(
            len(a) - 3
        )
        _, s, Vt = np.linalg.svd(H, full_matrices=False)
        rho = sigma / s[-1]
        if self.tracking is not None:
            U = f.P * np.sqrt(f.mass)
            noise = np.linalg.norm(
                U @ (np.sqrt(f.mass) * f.up) - self.tracking
            ) / np.sqrt(len(U) - 3)
            rho = min(rho, noise / np.linalg.svd(U, compute_uv=False)[-1])

        def pose(x):
            return error(self.to_frame(x), q, q0, dq, height)

        at = pose(sol.x)
        J = np.stack(
            [
                (pose(sol.x + direction) - at) / 1.0e-6
                for direction in np.eye(len(sol.x)) * 1.0e-6
            ],
            axis=1,
        )
        delta = J @ np.linalg.pinv(sol.jac)
        delta[:, : -len(a)] *= self.rms
        delta[:, -len(a) :] *= 0.22 * sigma
        position = np.linalg.norm(delta[:3], 2)
        angle = np.linalg.norm(delta[3:], 2)
        return rho, position, angle, at, Vt[-1]


def recover(A, B, tracking=False):
    G = B.mass - A.mass
    D = B.derivative - A.derivative
    K = (B.stiffness - A.stiffness) / 9.81
    active = G.diagonal() > 0.00012
    parent, _, _ = infer(A, B, active)
    ids = np.flatnonzero(active)
    o = ids[np.argsort(related(parent).sum(axis=0)[ids])]
    f, err = fit_pose(
        G[np.ix_(o, o)],
        D[np.ix_(o, o, o)],
        K[np.ix_(o, o)],
        o,
        (B.static - A.static)[o] / 9.81 if tracking else None,
    )
    return f, parent, err
