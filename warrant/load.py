"""All six base channels describe one common mass distribution."""

import numpy as np

from screw.infer import cross

from .slabs import Unresolved, enclose


def basis():
    """Coefficients [regressor, wrench channel, inertial parameter]."""
    eye = np.eye(3)
    B = np.zeros((13, 6, 10))
    for i, e in enumerate(eye):
        B[i, :3, 0] = e
        B[i, 3:, 1:4] = -cross(e)
        B[i + 3, :3, 1:4] = cross(e)
        B[i + 6, :3, 1:4] = cross(e) @ cross(e)
        f = eye[(i + 1) % 3]
        B[i + 9, :3, 1:4] = 0.5 * (cross(e) @ cross(f) + cross(f) @ cross(e))
        for j, (a, b) in enumerate([(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0)]):
            I = np.zeros((3, 3))
            I[a, b] = I[b, a] = 1.0
            B[i + 3, 3:, 4 + j] = I @ e
            B[i + 6, 3:, 4 + j] = cross(e) @ I @ e
            B[i + 9, 3:, 4 + j] = 0.5 * (cross(e) @ I @ f + cross(f) @ I @ e)
    return B


BASIS = basis()


def inertia(X, y, cap, archive, source):
    n = len(X)
    A = (X @ BASIS.reshape(13, -1)).reshape(n * 6, 10)
    F = np.column_stack((A, np.tile(np.eye(6), (n, 1))))
    return enclose(F, y[:, :6].ravel(), cap, np.eye(16)[:10], archive, source)


def load(X0, y, X, z, cap, archive, source):
    a, da = inertia(X0, y, cap, archive, source)
    b, db = inertia(X, z, cap, archive, source)
    v = b - a
    dv = da + db
    if v[0] <= dv[0]:
        raise Unresolved("mass")
    lever = v[1:4] / v[0]
    dr = np.linalg.norm(dv[1:4] + np.abs(lever) * dv[0]) / (v[0] - dv[0])
    return v, dv, lever, dr
