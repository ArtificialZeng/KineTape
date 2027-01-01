"""How motion changes motor coupling. Each subtree has ten latent inertia entries."""

import numpy as np
from scipy.spatial.transform import Rotation


def skew(x):
    return np.cross(x[..., None, :], np.eye(3)).swapaxes(-2, -1)


def basis():
    a = np.zeros((10, 6, 6))
    a[0, :3, :3] = np.eye(3)
    a[1:4, 3:, :3] = skew(np.eye(3))
    a[1:4, :3, 3:] = -a[1:4, 3:, :3]
    i, j = np.triu_indices(3)
    a[np.arange(4, 10), 3 + i, 3 + j] = 1.0
    a[np.arange(4, 10), 3 + j, 3 + i] = 1.0
    return a


BASE = basis()


def home(f):
    """Columns of the *composite* spatial inertia at each active cut."""
    n = len(f.W)
    p, w, z = f.P, f.W, f.up
    S = np.column_stack((p, w))
    C = BASE @ S.T  # basis, spatial, k
    F = C.transpose(2, 0, 1)  # k, basis, spatial
    m = F @ S.T
    B = np.concatenate(
        [
            np.cross(w[None], p[:, None]) - np.cross(w[:, None], p[None]),
            np.cross(w[None], w[:, None]),
        ],
        axis=2,
    )
    B *= np.tril(np.ones((n, n)), -1)[:, :, None]
    D = (B[:, None] @ BASE) @ S.T
    D = D + D.swapaxes(-2, -1)
    h = F[:, :, :3] @ z
    K = F[:, :, :3] @ np.cross(z, w).T
    return m, D, h, K


def adjoints(f, q):
    """Right action on rows of twists. x -> Ad(exp(-q S)) x."""
    w = q[:, None] * f.W
    R = Rotation.from_rotvec(w).as_matrix()
    a = np.linalg.norm(w, axis=1)
    b = 0.5 * np.sinc(a / (2 * np.pi)) ** 2
    c = np.where(
        a < 1e-4,
        1 / 6 - a * a / 120,
        (1 - np.sinc(a / np.pi)) / np.maximum(a * a, 1e-20),
    )
    d = np.cross(w, f.P)
    p = q[:, None] * (f.P + b[:, None] * d + c[:, None] * np.cross(w, d))
    T = np.zeros((len(w), 6, 6))
    T[:, :3, :3] = T[:, 3:, 3:] = R
    T[:, 3:, :3] = skew(p) @ R
    return T


def move(f, q):
    """Linear design for change of mass matrix and gravity vector at finite q."""
    n = len(f.W)
    S = np.column_stack((f.P, f.W))
    T = adjoints(f, q)
    X = np.zeros((n, n + 1, 6))
    X[:, -1, :3] = f.up
    for k in range(n):
        if k:
            X[k] = X[k - 1] @ T[k - 1]
        X[k, k] = S[k]
    new = X @ T
    old = np.zeros_like(X)
    old[:, -1, :3] = f.up
    old[:, :n] = S[None] * np.tri(n)[:, :, None]

    def contribution(J):
        return (J[:, None, :-1] @ BASE) @ J[:, None].swapaxes(-2, -1)

    blocks = contribution(new) - contribution(old)
    blocks[1:] -= blocks[:-1].copy()
    return blocks
