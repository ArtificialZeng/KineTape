"""Evaluator only. Introduce an exact kinematic singularity at q=0."""

import mujoco as mj
import numpy as np

from tare.blind import HiddenServo


def machine(seed, mode="load"):
    s = HiddenServo(seed, 6, mode)
    r = s.r
    j = int(np.random.default_rng(seed + 230922).choice(r.path))
    others = r.path[r.path != j]
    twists = np.column_stack((r.V[others], r.W[others]))
    _, _, Vt = np.linalg.svd(twists, full_matrices=True)
    normal = Vt[-1]
    dofs = np.flatnonzero(r.map[:, j])
    m = r.empty
    i = m.dof_jntid[dofs[0]]
    axis = m.jnt_axis[i].copy()
    if r.kind[j] == 1:
        perpendicular = normal[:3]
    else:
        pitch = 0 if r.kind[j] == 2 else r.map[dofs[1], j] / r.map[dofs[0], j]
        perpendicular = (
            normal[3:] + np.cross(normal[:3], m.jnt_pos[i]) + pitch * normal[:3]
        )
    if np.linalg.norm(perpendicular) > 1.0e-10:
        v = perpendicular / np.linalg.norm(perpendicular)
        axis -= v * (v @ axis)
        axis /= np.linalg.norm(axis)
    r.V[j] = r.W[j] = 0.0
    for d in dofs:
        h = m.dof_jntid[d]
        for model in (m, r.full):
            model.jnt_axis[h] = axis
        p = axis * r.map[d, j]
        if m.jnt_type[h] == mj.mjtJoint.mjJNT_SLIDE:
            r.V[j] += p
        else:
            r.W[j] = p
            r.V[j] += np.cross(m.jnt_pos[h], p)
    for model in (m, r.full):
        mj.mj_setConst(model, mj.MjData(model))
    return s


def metric(r, q):
    d = mj.MjData(r.full)
    d.qpos[:] = r.map @ q
    mj.mj_forward(r.full, d)
    J = np.empty((6, r.full.nv))
    mj.mj_jacBodyCom(r.full, d, J[:3], J[3:], r.cargo)
    J = J @ r.map[:, r.path]
    L = d.ximat[r.cargo].reshape(3, 3)
    I = L @ np.diag(r.full.body_inertia[r.cargo]) @ L.T
    return J, r.mass * (J[:3].T @ J[:3]) + J[3:].T @ I @ J[3:]


def request(r, approach, seed):
    from .task import frame

    H = np.array([0.0, 0.0, 1.0])
    E = frame(H, [r.pose(q)[0] for q in approach])
    x, R = r.pose(approach[0])
    hidden = approach[0].copy()
    d = np.random.default_rng(seed + 180031).uniform(-0.15, 0.15, len(hidden))
    hidden += d
    p, Q = r.pose(hidden)
    return E.T @ (p - x), E.T @ Q @ R.T @ E, hidden


def assess(r, qstar, qs):
    from scipy.spatial.transform import Rotation

    p, Q = r.pose(qstar)
    x, T = zip(*(r.pose(q) for q in qs), strict=True)
    mm = float(np.max(np.linalg.norm(np.array(x) - p, axis=1)) * 1000.0)
    deg = float(np.rad2deg(Rotation.from_matrix(np.array(T) @ Q.T).magnitude().max()))
    return {"mm": mm, "deg": deg, "ok": mm <= 1.0 and deg <= 0.5}
