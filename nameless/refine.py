"""Fit the tree directly to two sightings per point, eliminating latent points."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from moment.compact import basis
from stranger.sense import Body


def refine(body, ids, clouds, coordinates):
    # Keep an orthogonal chart at each initial hinge. The third component
    # of v is determined by w.v=0. P joints use just v.
    parts = []
    x0 = []
    for i, j, m, k, w, v, ew, ev in body.edges:
        start = len(x0)
        if k == "R":
            B = np.vstack([basis(w), w / np.linalg.norm(w)])
            x0.extend([*w, *(B[:2] @ v)])
        else:
            B = None
            x0.extend(v)
        parts.append((i, j, m, k, B, slice(start, len(x0)), ew, ev))

    def unpack(x):
        for i, j, m, k, B, block, ew, ev in parts:
            if k == "R":
                w = x[block][:3]
                v = x[block][3:] @ B[:2]
                v = v - ((w @ v) / (w @ B[2])) * B[2]
            else:
                w = np.zeros(3)
                v = x[block]
            yield (i, j, m, k, w, v, ew, ev)

    seen = np.stack([p[g] for p, g in zip(clouds, ids, strict=True)])
    q = coordinates[1:, body.motors, None]

    def residual(x):
        edges = list(unpack(x))
        w = q * np.array([e[4] for e in edges])
        v = q * np.array([e[5] for e in edges])
        a = np.linalg.norm(w, axis=-1, keepdims=True)
        c = np.maximum(a, 1e-5)
        cross = np.cross(w, v)
        dt = (
            v
            + 0.5 * np.sinc(a / (2 * np.pi)) ** 2 * cross
            + (c - np.sin(c)) / c**3 * np.cross(w, cross)
        )
        dR = Rotation.from_rotvec(w.reshape(-1, 3)).as_matrix().reshape(2, -1, 3, 3)
        R = np.empty((2, body.n + 1, 3, 3))
        t = np.zeros((2, body.n + 1, 3))
        R[:, 0] = np.eye(3)
        for l, (i, j, *_) in enumerate(edges):
            R[:, j] = R[:, i] @ dR[:, l]
            t[:, j] = t[:, i] + (R[:, i] @ dt[:, l, :, None])[..., 0]
        # Back-project all observations to the same home coordinates.
        one, two = (seen[1:] - t[:, 1:, None]) @ R[:, 1:]
        return np.stack(
            [
                seen[0, :, :2] - one[:, :2],
                seen[0, :, 2:] - two[:, :2],
                one[:, 2:] - two[:, 2:],
            ]
        ).ravel()

    solution = least_squares(residual, x0, method="lm", max_nfev=15)
    return Body(body.start, list(unpack(solution.x)), body.lim), float(
        np.linalg.norm(solution.fun.reshape(-1, 3), axis=1).max()
    )
