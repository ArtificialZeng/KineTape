"""Scoring only. True velocities and poses are never sent to the controller."""

import numpy as np
from scipy.spatial.transform import Rotation

from .goal import ANGLE, LEAD, TIP, TOL
from .world import pickup_velocity


def objective(s):
    r = s.r
    p, R = r.pose(s.start)
    v = pickup_velocity(r, s.start, s.velocity)
    z = np.array([0.0, 0.0, 1.0])
    step = LEAD * v + r.goal * z
    turn = TIP * np.cross(z, v)
    return p + step, Rotation.from_rotvec(turn).as_matrix() @ R, v


def assess(s, qs):
    target, U, _v = objective(s)
    pts = []
    rot = []
    for q in qs:
        p, R = s.r.pose(q)
        pts.append(p)
        rot.append(R)
    dt = np.linalg.norm(np.array(pts) - target, axis=1).max()
    dr = Rotation.from_matrix(np.array(rot) @ U.T).magnitude().max()
    return {
        "mm": float(1000 * dt),
        "deg": float(np.rad2deg(dr)),
        "ok": bool(dt <= TOL and dr <= ANGLE),
    }
