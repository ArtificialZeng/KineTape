"""Turn a measured acceleration into a family of payload-blind motions."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from glide.drive import DT, LIMIT, trajectory
from glide.dynamics import NODES, regressor
from stranger.policy import targets


def fit(body, x):
    q, v, a, u = x.transpose(1, 0, 2)
    X = regressor(body, q, v, a).reshape(-1, 13 * body.n)
    return np.linalg.lstsq(X, u.ravel(), rcond=1e-10)[0]


def angular(body, tip, q):
    R = body.forward(q)[1]
    W = np.zeros((3, body.n))
    for i, _, m, _, w, *_ in body.edges:
        if body.desc[m, tip]:
            W[:, m] = R[i] @ w
    return W


def launch(body, tip, theta, q, hold, goal):
    # The impulse points toward the free IK solution in the unloaded mass metric.
    end = targets(body, np.array([tip]), goal[None], q)
    z = np.zeros_like(q)
    Y = regressor(
        body, np.stack([q, q]), np.stack([z, z]), np.stack([z, 35 * (end - q)])
    )
    u = hold + (Y[1] - Y[0]) @ theta
    if np.max(abs(u)) > LIMIT:
        raise ValueError("first torque")
    return u, end


def transform(point):
    # Map [mass, first moment, symmetric inertia in orthonormal coordinates]
    # at the marked point back to the ten interpolation weights.
    x, y, z = (NODES - point).T
    w = -np.sqrt(2)
    M = np.array(
        [
            np.ones(len(x)),
            x,
            y,
            z,
            y * y + z * z,
            x * x + z * z,
            x * x + y * y,
            w * x * y,
            w * y * z,
            w * x * z,
        ]
    )
    return np.linalg.inv(M)


class Loaded:
    def __init__(self, body, tip, theta, q, hold, u, a):
        self.body = body
        self.tip = tip
        self.theta = theta
        self.q = q
        self.a = a
        self.W = angular(body, tip, q)
        self.R = body.forward(q)[1][tip]
        axis = self.W @ a
        self.strength = np.linalg.norm(axis)
        if self.strength < 1e-5:
            raise ValueError("small impulse")
        self.axis = axis / self.strength
        self.Z = slice(10 * (tip - 1), 10 * tip)
        self.T = transform(body.start.p[tip])
        at = np.stack([q, q])
        Y = regressor(body, at, at * 0, np.stack([np.zeros_like(q), a])).reshape(
            2 * body.n, -1
        )
        X = self.X = Y[:, self.Z] @ self.T
        b = np.r_[hold, u] - Y @ theta
        self.load, _, self.rank, s = np.linalg.lstsq(X, b, rcond=1e-9)
        if self.rank != 7:
            raise ValueError("payload rank")
        self.basis = np.linalg.svd(X, full_matrices=True)[2][self.rank :].T
        self.total = theta.copy()
        self.total[self.Z] += self.T @ self.load
        self.fit = float(np.max(abs(X @ self.load - b)))
        self.sv = s[self.rank - 1]

    def score(self, path):
        Y = regressor(self.body, *path)
        gap = np.linalg.norm(Y[:, :, self.Z] @ (self.T @ self.basis), axis=2)
        return Y @ self.total, float(np.max(gap))

    def endpoint(self, goal, free):
        # Simultaneously choose the final position and an unrestricted turn
        # around the single observed acceleration axis.
        b = self.body

        def residual(z):
            p, R, *_ = b.forward(z)
            phi = Rotation.from_matrix(R[self.tip] @ self.R.T).as_rotvec()
            transverse = phi - self.axis * (phi @ self.axis)
            return np.r_[p[self.tip] - goal, 0.22 * transverse, 0.0001 * (z - self.q)]

        sol = least_squares(
            residual, free, bounds=(-0.89, 0.89), max_nfev=70, gtol=1e-11, ftol=1e-11
        )
        return sol.x

    def straighten(self, q):
        # Iteratively project each pose using a transverse angular Jacobian.
        b = self.body
        a = self.axis
        P = np.eye(3) - np.outer(a, a)
        links = [e for e in b.edges if b.desc[e[2], self.tip]]

        def forward(x):
            R = np.broadcast_to(np.eye(3), (len(x), 3, 3))
            W = np.zeros((len(x), 3, b.n))
            for _, _, m, _, w, *_ in links:
                W[:, :, m] = R @ w
                R = R @ Rotation.from_rotvec(x[:, m, None] * w).as_matrix()
            return R, W

        for _ in range(7):
            R, W = forward(q)
            phi = Rotation.from_matrix(R @ self.R.T).as_rotvec()
            angle = phi @ a
            # Take the axial part of the rotation log and correct the world error.
            target = Rotation.from_rotvec(angle[:, None] * a).as_matrix()
            diff = Rotation.from_matrix(
                target @ self.R @ R.transpose(0, 2, 1)
            ).as_rotvec()
            e = diff @ P
            if np.max(abs(e)) < 2e-13:
                break
            A = P @ W
            step = np.linalg.solve(
                A @ A.transpose(0, 2, 1) + np.outer(a, a) + 1e-12 * np.eye(3),
                e[..., None],
            )
            q = q + (A.transpose(0, 2, 1) @ step)[..., 0]
        return q, float(np.max(np.linalg.norm(e, axis=1))), float(np.max(abs(angle)))

    def make(self, goal, free, mode):
        v = self.a * DT
        start = self.q + v * DT
        end = free if mode == "free" else self.endpoint(goal, free)
        q, dq, ddq = trajectory(start, v, end)
        gap = angle = None
        if mode == "project":
            q, gap, angle = self.straighten(q)
            q[0] = start
            dq = np.vstack([v, np.diff(q, axis=0) / DT])
            ddq = np.diff(dq, axis=0, append=dq[-1:]) / DT
        path = q, dq, ddq
        u, width = self.score(path)
        ik = float(np.linalg.norm(self.body.forward(q[-1])[0][self.tip] - goal))
        return (
            path,
            u,
            {
                "ik": ik,
                "angle": angle,
                "transverse": gap,
                "gap": width,
                "peak": float(np.max(abs(u))),
                "coordinate": float(np.max(abs(q))),
            },
        )
