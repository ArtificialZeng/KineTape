"""A late six-dimensional request in the approach frame."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from plumb.algebra import moving
from tare.goal import ANGLE, TOL

from .fit import uncertainty
from .task import frame

CAP = 0.28


def pose(f, anchor, approach, delta, turn):
    E = frame(f.up, [moving(f, q[f.order])[0] for q in approach])
    p, R = moving(f, anchor[f.order])
    return p + E @ delta, E @ turn @ E.T @ R


def error(f, q, args):
    p, U = pose(f, *args)
    y, S = moving(f, q[f.order])
    return np.r_[y - p, Rotation.from_matrix(S @ U.T).as_rotvec()]


def correct(f, args):
    o = f.order
    start = args[0]
    x = start[o]
    target, U = pose(f, *args)
    margin = CAP - 0.0005

    def residual(d):
        p, R = moving(f, x + d)
        return np.r_[
            (p - target) / TOL,
            Rotation.from_matrix(R @ U.T).as_rotvec() / ANGLE,
            d * 0.07,
            1800.0 * max(0.0, np.linalg.norm(d) - margin),
        ]

    q = start.copy()
    sol = least_squares(residual, np.zeros_like(x), max_nfev=35, gtol=1.0e-8)
    q[o] += sol.x * min(1.0, margin / max(1.0e-12, np.linalg.norm(sol.x)))
    return q


def plan(h, args):
    f = h.f
    q = correct(f, args)
    pos, angle = uncertainty(h, lambda t: error(t, q, args))
    return q, float(max(pos / TOL, angle / ANGLE))
