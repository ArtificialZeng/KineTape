"""Empirical orientation test for near-degenerate metric matches."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from nameless.triangle import align


def screen(G, local, views, rho):
    if not rho:
        return True
    w, V = np.linalg.eigh(G)
    shape = V[:, 3:] * np.sqrt(np.maximum(w[3:], 0.0))
    r, t = align(shape[local[0]], views[0], False)
    shape = shape @ r.T + t
    initial = []
    for j in [1, 2]:
        r, t = align(views[j], shape[local[j]], True)
        initial.extend([*Rotation.from_matrix(r).as_rotvec(), *t])

    def residual(x):
        z = x.reshape(2, 6)
        r = Rotation.from_rotvec(z[:, :3]).as_matrix()
        a, b = np.asarray(views[1:]) @ r.transpose(0, 2, 1) + z[:, None, 3:]
        return np.stack(
            [views[0][:2] - a[:2], views[0][2:] - b[:2], a[2:] - b[2:]]
        ).ravel()

    # A true pair of rigid transforms makes each discrepancy at most 2*rho.
    # A local optimizer can miss that pair. No global guarantee is implied.
    res = least_squares(residual, initial, method="lm", max_nfev=20)
    return np.linalg.norm(res.fun) <= 2 * np.sqrt(6) * rho + 1e-10
