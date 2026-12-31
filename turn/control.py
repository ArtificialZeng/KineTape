"""A body-frame wrench program using at most two measured angular responses."""

import warnings

import numpy as np
from scipy.spatial.transform import Rotation

DT = 0.001
UP = np.array([0.0, 0.0, 9.81])
BLOCK = 650
HOLD = 200


def unit(x):
    return x / np.linalg.norm(x)


def rot(x):
    return Rotation.from_rotvec(x).as_matrix()


def log(R):
    return Rotation.from_matrix(R).as_rotvec()


def smooth(x):
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10 + x * (-15 + 6 * x))


def basis(a, b):
    u = unit(a)
    n = unit(np.cross(u, b))
    return np.stack([u, np.cross(n, u), n], axis=1)


def complete(A, B, Q):
    """Symmetric completion at the midpoint of the physical moment interval."""
    known = Q.T @ B @ np.linalg.inv(Q[:, :2].T @ A)
    J = np.zeros((3, 3))
    J[:, :2] = known
    J[:2, 2] = known[2]
    J = (J + J.T) * 0.5
    S = np.trace(J) * np.eye(3) / 2 - J
    dS = np.diag([0.5, 0.5, -0.5])
    roots = np.linalg.eigvals(np.linalg.solve(dS, -S))
    if max(abs(roots.imag)) > 1e-8:
        raise ValueError("nonphysical measurements")
    edges = np.sort(roots.real)
    lo, hi = edges[-2:]
    J[2, 2] = (lo + hi) / 2
    if np.linalg.eigvalsh(np.trace(J) * np.eye(3) / 2 - J).min() < -1.0e-9:
        raise ValueError("nonphysical completion")
    return Q @ J @ Q.T, [float(lo), float(hi)]


def measure(hold, goal, target, step):
    """Only hold, requested pose and a step interface. Brake steps return no data."""
    m = hold[2] / UP[2]
    c = np.cross(UP, hold[3:]) / (m * (UP @ UP))
    T = np.eye(3)
    A = []
    B = []
    if np.linalg.norm(log(target)) < 1e-10 and np.linalg.norm(goal[:2]) < 1e-10:
        # The missing vertical first moment cannot affect vertical translation.
        return m, c, T, np.zeros((3, 3)), np.eye(3), [], 0
    direction = log(target)
    if np.linalg.norm(direction[:2]) < 1e-5:
        direction = np.array([1.0, 0.26, 0.11])
    for k in range(2):
        torque = 0.038 * m * unit(direction)
        F = T.T @ (m * UP)
        stamp = hold[3:] if k == 0 else np.cross(c, F)
        alpha, acc = step(np.r_[F, stamp + torque], True)
        A.append(alpha)
        B.append(torque)
        if k == 0:
            # Marker acceleration at the start equals -alpha cross c.
            d = np.cross(alpha, np.eye(3)[2])
            if d @ d < 1e-10:
                raise ValueError("vertical response")
            c[2] = (-acc - np.cross(alpha, c)) @ d / (d @ d)
        # At the next tick the body angular velocity is DT*alpha. Its
        # gyroscopic term vanishes since it is parallel to alpha only when
        # alpha is principal. Evaluate the general term explicitly.
        T = T @ rot(DT**2 * alpha)
        F = T.T @ (m * UP)
        brake = -torque + DT**2 * np.cross(alpha, torque)
        step(np.r_[F, np.cross(c, F) + brake], False)
        if k == 0:
            u = unit(alpha)
            phi = log(T.T @ target)
            if np.linalg.norm(np.cross(phi, u)) < 1e-9:
                J = np.outer(torque, alpha) / (alpha @ alpha)
                return m, c, T, J, basis(u, np.eye(3)[np.argmin(abs(u))]), [], 1
            # Excite a missing direction needed for the requested turn.
            direction = phi - u * (phi @ u)
    Q = basis(*A)
    J, interval = complete(np.stack(A, axis=1), np.stack(B, axis=1), Q)
    return m, c, T, J, Q, interval, 2


def segments(T, target, Q, adaptive):
    error = T.T @ target
    if not adaptive:
        x = log(error)
        return [
            (
                np.linalg.norm(x),
                unit(x) if np.linalg.norm(x) > 0 else Q[:, 0],
                3 * BLOCK,
            )
        ]
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        angles = Rotation.from_matrix(Q.T @ error @ Q).as_euler("XYX")
    return [(angle, Q[:, i], BLOCK) for angle, i in zip(angles, (0, 1, 0), strict=True)]


def plan(info, goal, target, adaptive=True):
    m, c, T, J, Q, interval, count = info
    path = [T[None]]
    velocity = [np.zeros((1, 3))]
    angles = []
    for phi, axis, n in segments(T, target, Q, adaptive):
        angles.append(float(phi))
        # A repeated endpoint forces zero speed before switching axis.
        angle = phi * smooth(np.arange(n + 1) / (n - 1))
        path.append(T @ rot(angle[1:, None] * axis))
        velocity.append(np.diff(angle)[:, None] * axis / DT)
        T = path[-1][-1]
    R = np.concatenate([*path, np.broadcast_to(T, (HOLD, 3, 3))])
    w = np.vstack([*velocity, np.zeros((HOLD, 3))])
    alpha = np.diff(w, axis=0) / DT
    w = w[:-1]
    # Center displacement is exactly known even for vertical transport.
    x = c + smooth(np.arange(len(R))[:, None] / (3 * BLOCK - 1)) * (
        goal + target @ c - c
    )
    vel = np.vstack([np.zeros(3), np.diff(x, axis=0) / DT])
    force = np.einsum("nij,ni->nj", R[:-1], m * (UP + np.diff(vel, axis=0) / DT))
    torque = alpha @ J.T + np.cross(w, w @ J.T) + np.cross(c, force)
    n = Q[:, 2]
    sensitivity = (alpha @ n)[:, None] * n + np.cross(w, (w @ n)[:, None] * n)
    radius = (
        None
        if count < 2
        else float(
            0.5
            * (interval[1] - interval[0])
            * np.max(np.linalg.norm(sensitivity, axis=1))
        )
    )
    return np.c_[force, torque], {
        "angles": angles,
        "radius": radius,
        "peak": float(np.max(np.linalg.norm(torque, axis=1))),
        "target_error": float(np.linalg.norm(T - target)),
    }
