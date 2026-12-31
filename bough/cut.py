"""Choose concurrent secondary motions that leave enough uncontaminated moments."""

import numpy as np

from compass.policy import bands, trimmed
from tray.policy import geometry, vertical

AT = 3020
ALLOW = 0.0035
BUDGET = 0.009


def partition(visible, ordered, seen):
    off = np.setdiff1d(np.arange(len(seen)), visible)
    indices = seen[np.ix_(ordered, off)]
    depth = np.max(np.arange(1, len(visible) + 1)[:, None] * indices, axis=0)
    return off, depth


def cut(body, mass, plan, vis, seen):
    order = np.array(vis)[body.motors]
    off, depth = partition(vis, order, seen)
    _, R, J, W = geometry(body, body.n, plan.q[AT])
    H = mass * vertical(J, W)[:, 1:] @ R[:2, :2]
    sigma = []
    for k in range(len(vis) - 1):
        rows = body.motors[k:]
        sigma.append(float(np.linalg.svd(H[rows], compute_uv=False)[-1]))
    k = max((i for i, s in enumerate(sigma) if s * ALLOW >= BUDGET), default=0)
    active = off[depth <= k]
    # Keep every unaffected equation even if the optimal cut is not occupied.
    use = int(max(depth[depth <= k], default=0))
    return off, depth, active, k, body.motors[use:], sigma


def infer(law, first, Q, U, rows):
    H, y, eps, *_ = bands(law, first, Q, U)
    x = np.linalg.lstsq(H[rows] / eps[rows, None], y[rows] / eps[rows], rcond=None)[0]
    return {
        "x": x,
        "H": H,
        "y": y,
        "eps": eps,
        "trim": trimmed(H, y, eps),
        "all": np.linalg.lstsq(H, y, rcond=None)[0],
    }
