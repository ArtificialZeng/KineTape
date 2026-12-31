"""Infer signed spatial joint directions and read a loaded moment in that frame."""

import numpy as np
from scipy.spatial.transform import Rotation

from fingertip.identify import blocks
from fingertip.policy import coordinates
from glide.drive import DT
from sweep.weak import difference, windows


def inertia(body, q, u, ix, off):
    q, u = q[680:], u[680:]
    _, J, *_ = blocks(coordinates(body), q[:, ix][:, body.motors])
    R = J[:, :, :3]
    spin = Rotation.from_matrix(R[:-1].transpose(0, 2, 1) @ R[1:]).as_rotvec() / DT
    alpha = np.diff(spin, axis=0) / DT
    z, v, a = difference(q[:, off])
    H = windows(len(z), width=206, stride=20)
    A = H @ np.column_stack([alpha, np.ones(len(z))])
    C = []
    for k, j in enumerate(off):
        X = np.column_stack([A, H @ a[:, k], H @ v[:, k]])
        coef = np.linalg.lstsq(X, H @ u[1:, j], rcond=None)[0]
        C.append(coef[:3])
    return np.array(C)


def effort(u, off):
    w = np.sin(np.pi * (np.arange(len(u)) + 0.5) / len(u)) ** 2
    return (w / w.sum()) @ u[:, off]


def observe(body, bias, ix, off, q, u):
    w = np.sin(np.pi * (np.arange(len(q)) + 0.5) / len(q)) ** 2
    R = body.forward((w / w.sum()) @ q[:, ix])[1][-1]
    return R[2], effort(u, off) - bias
