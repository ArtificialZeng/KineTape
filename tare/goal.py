"""A task defined by gravity and the incoming load motion, with no compass."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from plumb.algebra import moving

LEAD = 0.085
TIP = 0.65
TOL = 0.001
ANGLE = np.deg2rad(0.5)


def arrival(f, q0, dq):
    s = q0[f.order]
    step = dq[f.order] * 1.0e-5
    return (moving(f, s + step)[0] - moving(f, s - step)[0]) / 2.0e-5


def target(f, start, velocity, height):
    p, R = moving(f, start[f.order])
    v = arrival(f, start, velocity)
    d = p + height * f.up + LEAD * v
    T = Rotation.from_rotvec(TIP * np.cross(f.up, v)).as_matrix()
    return d, T @ R


def error(f, q, q0, velocity, height):
    d, T = target(f, q0, velocity, height)
    y, U = moving(f, q[f.order])
    return np.r_[y - d, Rotation.from_matrix(U @ T.T).as_rotvec()]


def command(f, q0, velocity, height):
    d, T = target(f, q0, velocity, height)
    s = q0[f.order]
    p, R = moving(f, s)
    xi = np.r_[d - p, Rotation.from_matrix(T @ R.T).as_rotvec()]
    first = s + np.linalg.pinv(np.vstack([f.P.T, f.W.T])) @ xi

    def residual(x):
        y, S = moving(f, x)
        return np.r_[
            y - d,
            0.13 * Rotation.from_matrix(S @ T.T).as_rotvec(),
            0.00035 * (x - first),
        ]

    q = q0.copy()
    q[f.order] = least_squares(
        residual,
        np.clip(first, -0.48, 0.48),
        bounds=(-0.5, 0.5),
        max_nfev=42,
        gtol=1.0e-10,
    ).x
    return q


def margin(delta, x, radius, height, tol=TOL):
    """Exact containment test for a ball of vertical vectors at fixed geometry."""
    u = height**2 - tol**2
    return (
        tol * np.linalg.norm(delta) / u
        - np.linalg.norm(x - height * delta / u)
        - radius
    )


def tilt_bound(turn, b, radius, u):
    """Inversion sends a ball avoiding zero to another ball. Cross product gives a disk."""
    scale = b @ b - radius**2
    if scale <= 0:
        return np.pi
    center = TIP * np.cross(b, u) / scale
    return min(
        np.pi,
        Rotation.from_matrix(
            turn @ Rotation.from_rotvec(center).as_matrix().T
        ).magnitude()
        + TIP * radius * np.linalg.norm(u) / scale,
    )


def envelope(f, q, q0, dq, height, radius):
    m = np.sqrt(f.mass)
    u = m * arrival(f, q0, dq)
    x = m * f.up
    y, R = moving(f, q[f.order])
    p, T = moving(f, q0[f.order])
    return margin(m * (y - p) - LEAD * u, x, radius, height), tilt_bound(
        R @ T.T, x, radius, u
    )
