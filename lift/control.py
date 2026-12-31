"""Joint-space motion planning with an incompletely measured rigid load."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from glide.drive import DT, LIMIT, trajectory
from glide.dynamics import regressor
from orbit.approach import infer
from transport.bounds import pack, symmetric
from transport.motion import Loaded, angular, fit
from turn.control import log, unit


def posture(b, tip, q, goal, target, *, retry=False):
    def residual(x):
        p, R, *_ = b.forward(x)
        return np.r_[p[tip] - goal, 0.23 * log(target.T @ R[tip]), 0.00002 * (x - q)]

    res = least_squares(
        residual, q, bounds=(-0.87, 0.87), max_nfev=100, gtol=1.0e-12, ftol=1.0e-12
    )
    if retry and max(abs(res.fun[:6])) > 0.0001:
        seeds = [
            np.zeros_like(q),
            -q,
            *np.random.default_rng(319).uniform(-0.65, 0.65, (8, len(q))),
        ]
        for start in seeds:
            candidate = least_squares(
                residual,
                start,
                bounds=(-0.87, 0.87),
                max_nfev=100,
                gtol=1e-12,
                ftol=1e-12,
            )
            if candidate.cost < res.cost:
                res = candidate
            if max(abs(res.fun[:6])) <= 0.0001:
                break
    if max(abs(res.fun[:6])) > 0.0001:
        raise ValueError("pose IK")
    return res.x


def rotations(b, tip, q):
    R = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    W = np.zeros((len(q), 3, b.n))
    for _, _, m, _, w, *_ in b.edges:
        if b.desc[m, tip]:
            W[:, :, m] = R @ w
            R = R @ Rotation.from_rotvec(q[:, m, None] * w).as_matrix()
    return R, W


def horizontal(b, tip, q, n):
    # All perturbations have zero endpoint position and slope.
    t = np.linspace(0, 1, 1501)[:, None]
    k = np.arange(11)[None, :]
    B = np.sin(np.pi * t) ** 2 * np.cos(k * np.pi * t) / (1 + k * k)
    B[[0, -1]] = 0.0
    ref = q[: len(t)]
    target = ref.copy()
    best = ref.copy()
    loss = np.inf
    damping = 1.0e-5
    coeff = np.zeros((B.shape[1], b.n))
    for _ in range(12):
        R, W = rotations(b, tip, target)
        rel = R[:-1].transpose(0, 2, 1) @ R[1:]
        x = Rotation.from_matrix(rel).as_rotvec()
        err = x @ n / DT
        score = np.mean(err**2) + damping * np.sum(coeff**2)
        if score < loss:
            best = target
            loss = score
        if np.max(abs(err)) < 1e-6:
            break
        # Inverse transpose of the SO(3) left Jacobian acting on n.
        cross = np.cross(x, n)
        dual = (
            n
            + 0.5 * cross
            + (1 / 12 + np.sum(x * x, axis=1)[:, None] / 720) * np.cross(x, cross)
        )
        vec = (R[:-1] @ dual[..., None])[..., 0]
        g = np.einsum("ij,ijk->ik", vec, W[:-1])
        h = np.einsum("ij,ijk->ik", vec, W[1:])
        D = (
            (B[1:, :, None] * h[:, None, :] - B[:-1, :, None] * g[:, None, :]) / DT
        ).reshape(len(err), -1)
        ridge = len(err) * damping
        new = np.linalg.solve(
            D.T @ D + ridge * np.eye(D.shape[1]), D.T @ (D @ coeff.ravel() - err)
        ).reshape(coeff.shape)
        delta = B @ (new - coeff)
        lam = min(1.0, 0.14 / max(np.max(abs(delta)), 1.0e-12))
        coeff += lam * (new - coeff)
        target = ref + B @ coeff
    return np.vstack([best, q[len(t) :]])


def mid(s, X, y):
    # The second impulse may reveal a tenth direction through tiny Euler
    # artifacts. Discard it explicitly and keep a symmetric rank-one variation.
    U, d, V = np.linalg.svd(X, full_matrices=False)
    if d[8] < 1.0e-9 * d[0]:
        raise ValueError("not enough independent axes")
    fit0 = V[:9].T @ ((U[:, :9].T @ y) / d[:9])
    K = symmetric(V[9, 4:])
    lam, Q = np.linalg.eigh(K)
    n = Q[:, np.argmax(abs(lam))]
    # Ensure exactly perpendicular to the first observed axis.
    e = s.R.T @ s.axis
    n = unit(n - e * (e @ n))
    H = np.outer(n, n)
    direction = np.r_[np.zeros(4), pack(H)]
    load = fit0 - direction * (direction @ fit0)
    c = load[1:4] / load[0]
    J = symmetric(load[4:])
    S = 0.5 * np.trace(J) * np.eye(3) - J - load[0] * np.outer(c, c)
    roots = np.linalg.eigvals(np.linalg.solve(0.5 * np.eye(3) - H, -S))
    if np.max(abs(roots.imag)) > 1.0e-6:
        raise ValueError("infeasible inertia")
    lo, hi = np.sort(roots.real)[-2:]
    if np.linalg.eigvalsh(S + (0.5 * np.eye(3) - H) * ((lo + hi) / 2))[0] < -1e-7:
        raise ValueError("outside cone")
    center = load + direction * ((lo + hi) / 2)
    return (
        n,
        center,
        direction,
        lo,
        hi,
        float(max(abs(X @ center - y))),
        float(d[-1] / d[0]),
    )


class Planner:
    def __init__(self, p, *, robust=False):
        self.robust = robust
        self.adapted = False
        self.body, _, self.tip, _ = infer(p)
        self.theta = fit(self.body, p["measurements"])
        self.q = q = p["dock"]
        self.hold = p["hold"]
        self.goal = p["destination"]
        self.R = p["rotation"]
        self.end = posture(self.body, self.tip, q, self.goal, self.R, retry=robust)
        Y = regressor(
            self.body,
            np.stack([q, q]),
            np.zeros((2, len(q))),
            np.stack([q * 0, 35 * (self.end - q)]),
        )
        self.first = self.hold + (Y[1] - Y[0]) @ self.theta

    def after_one(self, a):
        b = self.body
        self.s = s = Loaded(b, self.tip, self.theta, self.q, self.hold, self.first, a)
        self.v = v = DT * a
        self.p = p = self.q + DT * v
        from transport.bounds import audit

        path = trajectory(p, v, self.end)
        u, _ = s.score(path)
        bounds, centered = audit(s, path, u)
        gap = bounds["radius"]
        peak = bounds["mid_peak"]
        coord = float(np.max(abs(path[0])))
        return (
            path,
            centered,
            {
                "peak": peak,
                "coordinate": coord,
                "gap": gap,
                "allow": bool(
                    s.fit < 1e-6 and peak <= LIMIT and coord <= 0.9 and gap <= 0.055
                ),
            },
        )

    def second(self):
        b, p, v, s = self.body, self.p, self.v, self.s
        W = angular(b, self.tip, p)
        phi = log(self.R @ s.R.T)
        transverse = phi - s.axis * (s.axis @ phi)
        if np.linalg.norm(transverse) < 1.0e-5:
            raise ValueError("collinear target")
        desire = np.linalg.pinv(W) @ (6 * unit(transverse))
        self.u2 = regressor(b, p, v, desire)[0] @ s.total
        self.requested_peak = float(max(abs(self.u2)))
        if self.robust and self.requested_peak > LIMIT:
            # Keep the transverse objective, damping large joint accelerations.
            self.adapted = True
            axis = 6 * unit(transverse)
            for d in (0.03, 0.10, 0.30, 1.0, 3.0):
                desire = W.T @ np.linalg.solve(W @ W.T + d * d * np.eye(3), axis)
                self.u2 = regressor(b, p, v, desire)[0] @ s.total
                if max(abs(self.u2)) <= LIMIT:
                    break
        return self.u2

    def identify(self, a):
        s = self.s
        Y = regressor(self.body, self.p, self.v, a)[0]
        X = np.vstack([s.X, Y[:, s.Z] @ s.T])
        y = np.r_[s.X @ s.load, self.u2 - Y @ self.theta]
        self.n, load, direction, self.lo, self.hi, self.res, self.tenth = mid(s, X, y)
        self.total = self.theta.copy()
        self.total[s.Z] += s.T @ load
        self.delta = s.T @ direction
        self.speed = self.v + DT * a
        self.start = self.p + DT * self.speed
        return {
            "fit": self.res,
            "tenth_ratio": self.tenth,
            "n": self.n,
            "interval": [self.lo, self.hi],
            "first_fit": s.fit,
        }

    def make(self, correct):
        q, v, a = trajectory(self.start, self.speed, self.end)
        if correct:
            q = horizontal(self.body, self.tip, q, self.n)
            v = np.vstack([self.speed, np.diff(q, axis=0) / DT])
            a = np.diff(v, axis=0, append=v[-1:]) / DT
        path = q, v, a
        Y = regressor(self.body, *path)
        u = Y @ self.total
        gap = float(
            np.max(abs(Y[:, :, self.s.Z] @ self.delta)) * (self.hi - self.lo) / 2
        )
        peak = float(np.max(abs(u)))
        coord = float(np.max(abs(q)))
        note = {
            "gap": gap,
            "peak": peak,
            "coordinate": coord,
            "travel": float(np.sum(abs(np.diff(q, axis=0)))),
            "allow": bool(
                peak <= LIMIT
                and coord <= 0.90
                and gap <= 0.055
                and self.res < 1.0e-6
                and self.s.fit < 1.0e-6
            ),
        }
        return path, u, note

    def choose(self):
        programs = {"direct": self.make(False), "lift": self.make(True)}
        options = [k for k, (_, _, z) in programs.items() if z["allow"]]
        return min(
            options, key=lambda k: programs[k][2]["gap"], default="decline"
        ), programs
