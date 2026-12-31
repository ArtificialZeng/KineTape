"""World twists and a linear inverse-dynamics basis, independent of MuJoCo."""

import numpy as np
from scipy.spatial.transform import Rotation

# Evaluation nodes for the 10 coefficients of a quadratic on R^3.
# Signed weights represent a linear functional, not ten physical particles.
NODES = 0.5 * np.array(
    [
        [0, 0, 0],
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
        [-1, 0, 0],
        [0, -1, 0],
        [0, 0, -1],
        [1, 1, 0],
        [1, 0, 1],
        [0, 1, 1],
    ],
    float,
)


def mat(R, v):
    return (R @ v[..., None])[..., 0]


def regressor(body, q, velocity, acceleration):
    """Rows [time, motor, parameter]. Gravity is vertical and fixed."""
    q, dq, ddq = map(np.atleast_2d, (q, velocity, acceleration))
    h, n = q.shape
    if n != body.n or dq.shape != q.shape or ddq.shape != q.shape:
        raise ValueError("bad encoder packet")
    Y = np.zeros((h, n, 13 * n))
    root = np.zeros((h, 3))
    states = [None] * (n + 1)
    states[0] = (np.broadcast_to(np.eye(3), (h, 3, 3)), root, root, root, root, root)
    axes = np.zeros((h, n, 3))
    vel = np.zeros_like(axes)
    for i, j, m, _, w, v, *_ in body.edges:
        R, t, W, V, dW, dV = states[i]
        angle = q[:, m, None] * w
        a = np.linalg.norm(angle, axis=-1, keepdims=True)
        c = np.maximum(a, 1e-5)
        step = q[:, m, None] * v
        b = np.cross(angle, step)
        dr = Rotation.from_rotvec(angle).as_matrix()
        dt = (
            step
            + 0.5 * np.sinc(a / (2 * np.pi)) ** 2 * b
            + (c - np.sin(c)) / c**3 * np.cross(angle, b)
        )
        r = R @ dr
        s = t + mat(R, dt)
        axis = axes[:, m] = R @ w
        shift = vel[:, m] = R @ v + np.cross(t, axis)
        u = dq[:, m, None]
        du = ddq[:, m, None]
        spin = W + axis * u
        linear = V + shift * u
        alpha = dW + axis * du + np.cross(W, axis) * u
        accel = dV + shift * du + (np.cross(W, shift) + np.cross(V, axis)) * u
        states[j] = (r, s, spin, linear, alpha, accel)
        p = NODES @ r.transpose(0, 2, 1) + s[:, None]
        speed = linear[:, None] + np.cross(spin[:, None], p)
        force = (
            accel[:, None]
            + np.cross(alpha[:, None], p)
            + np.cross(spin[:, None], speed)
        )
        force[:, :, 2] += 9.81
        torque = np.cross(p, force)
        cols = slice((j - 1) * 10, j * 10)
        active = np.flatnonzero(body.desc[:, j])
        Y[:, active, cols] = np.einsum(
            "hmc,hbc->hmb", vel[:, active], force
        ) + np.einsum("hmc,hbc->hmb", axes[:, active], torque)
    k = np.arange(n)
    Y[:, k, 10 * n + k] = ddq
    Y[:, k, 11 * n + k] = dq
    Y[:, k, 12 * n + k] = q
    return Y


class Predictor:
    """Recover only the dynamics outputs tested by a new maneuver."""

    def __init__(self, body, rows, meter):
        q, v, a, y = map(np.asarray, zip(*rows, strict=True))
        X = regressor(body, q, v, a).reshape(-1, 13 * body.n)
        y = y.ravel()
        self.factor(body, X, y, meter)

    def factor(self, body, X, y, meter):
        u, s, vt = np.linalg.svd(X, full_matrices=False)
        rank = int(np.sum(s > max(s[0] * 1e-10, 1e-11)))
        self.rank = rank
        self.X = X
        self.v = vt[:rank]
        self.s = s[:rank]
        self.theta = ((u[:, :rank].T @ y) / self.s) @ self.v
        self.res = y - X @ self.theta
        self.rms = float(np.mean(self.res**2) ** 0.5)
        self.radius = np.sqrt(len(y)) * meter
        self.body = body

    def test(self, q, v, a):
        Y = regressor(self.body, q, v, a).reshape(-1, self.X.shape[1])
        self.last = Y @ self.theta
        proj = Y @ self.v.T
        gap = np.linalg.norm(Y - proj @ self.v, axis=1)
        width = self.radius * np.linalg.norm(proj / self.s, axis=1)
        return {
            "gap": float(gap.max()),
            "width": float(width.max()),
            "rank": self.rank,
            "parameters": len(self.theta),
            "rms": self.rms,
        }

    def check_path(self, q, v, a):
        diag = self.test(q, v, a)
        return self.last.reshape(len(q), -1), diag

    def forces(self, q, v, a):
        return np.concatenate(
            [
                regressor(self.body, q[s : s + 128], v[s : s + 128], a[s : s + 128])
                @ self.theta
                for s in range(0, len(q), 128)
            ]
        )
