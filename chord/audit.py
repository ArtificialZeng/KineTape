"""External evaluator in simulator coordinates. No controller import from here."""

import mujoco as mj
import numpy as np


def reference(r, q, s=None):
    load = s is not None
    m, d = r.modes[2 if load else 0]
    mass = r.modes[0][0].body_mass.sum()
    ports = [m.joint(f"p{i}") for i in range(r.n)]
    indices = [j.qposadr[0] for j in ports]
    mapping = np.zeros((m.nv - 3, m.nv - 3))
    mapping[:3, :3] = np.eye(3)
    for i, p in enumerate(ports):
        mapping[p.dofadr[0] - 3, 3 + i] = 1
    if load:
        f = m.joint("flex")
        u = f.dofadr[0] - 3
        mapping[u : u + 3, -3:] = r.directions
    A = np.zeros((m.nv, m.nv))
    matrices = []
    for k, row in enumerate(q):
        d.qpos[:] = m.qpos0
        d.qpos[indices] = row
        if load:
            d.qpos[r.flexidx : r.flexidx + 3] = r.directions @ s[k]
        mj.mj_forward(m, d)
        mj.mj_fullM(m, d, A)
        core = A[3:, 3:] - A[3:, :3] @ np.linalg.solve(A[:3, :3], A[:3, 3:])
        matrices.append(
            mapping.T @ (core - np.diag(m.dof_armature[3:])) @ mapping / mass
        )
    return np.stack(matrices)
