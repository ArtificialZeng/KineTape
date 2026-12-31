"""Pure online decisions. The port API exposes no simulator or body labels."""

import warnings
from dataclasses import dataclass

import numpy as np
from scipy.optimize import OptimizeWarning, least_squares, linprog

from .inflight import Moving, dynamic
from .sense import detect, norm


def targets(body, tips, goal, previous):
    """Solve point constraints jointly, with a small minimum-motion preference."""
    n = body.n

    def residual(q):
        return np.r_[(body.forward(q)[0][tips] - goal).ravel(), 0.00030 * q]

    def derivative(q):
        jac, _ = body.jacobian(body.forward(q))
        return np.vstack([jac[tips].reshape(-1, n), 0.00030 * np.eye(n)])

    candidates = []
    for x in [np.zeros(n), previous, -previous, np.sin(np.arange(n) + 1) * 0.3]:
        sol = least_squares(
            residual,
            np.clip(x, -0.7, 0.7),
            jac=derivative,
            bounds=(-0.79, 0.79),
            gtol=1e-9,
            ftol=1e-9,
            xtol=1e-9,
            max_nfev=60,
        )
        candidates.append(sol)
        if max(abs(sol.fun[:-n])) < 0.00012:
            break
    return min(candidates, key=lambda s: s.cost).x


class Evidence:
    def __init__(self, body, frames):
        self.body = body
        if isinstance(frames[0], Moving):
            rows = [dynamic(body, f) for f in frames]
            self.X = np.vstack([x for x, _, _ in rows])
            self.d = np.hstack([d for _, d, _ in rows])
            self.y = np.hstack([y for _, _, y in rows])
        else:
            data = [body.forces(f.q, body.measure(f)) for f in frames]
            self.X = np.vstack([x for x, _ in data])
            self.d = np.hstack([b + body.lim.hold for _, b in data])
            self.y = np.hstack([f.u for f in frames])
        self.lo = np.repeat([0.04, 0.10], body.n)
        self.hi = np.repeat([0.26, 1.40], body.n)
        self.mid = (self.lo + self.hi) / 2
        self.rad = (self.hi - self.lo) / 2
        self.C = np.vstack([self.X, -self.X])
        self.b = np.r_[self.y + self.d, -self.y + self.d]
        self.bounds = list(zip(self.lo, self.hi))
        self.highs_options = {"threads": 1}

    def upper(self, a):
        with warnings.catch_warnings():
            # SciPy forwards this native HiGHS option with a warning.
            warnings.filterwarnings(
                "ignore", "Unrecognized options detected.*threads", OptimizeWarning
            )
            sol = linprog(
                -a,
                A_ub=self.C,
                b_ub=self.b,
                bounds=self.bounds,
                method="highs",
                options=self.highs_options,
            )
        # A previous SciPy user may have initialized a different process-wide
        # HiGHS thread pool. Follow that setting if the solver did not start.
        if sol.status == 4 and "Not Set" in sol.message and self.highs_options:
            self.highs_options = {}
            return self.upper(a)
        if sol.status == 2:
            raise ValueError("inconsistent observations")
        if not sol.success:
            raise RuntimeError(
                f"effort LP failed with status {sol.status}: {sol.message}"
            )
        # Re-evaluate a valid upper bound from any dual coefficients and box slack.
        w = np.maximum(0.0, -sol.ineqlin.marginals)
        z = a - w @ self.C
        return w @ self.b + z @ self.mid + abs(z) @ self.rad + 1e-9, sol.x

    def intervals(self, A):
        plus, minus = [], []
        pairs = []
        for a in A:
            h, p = self.upper(a)
            l, m = self.upper(-a)
            plus.append(h)
            minus.append(-l)
            pairs.append((p, m))
        return np.array(minus), np.array(plus), pairs

    def probe(self, q, prev, worst, models):
        """Choose a motion that separates the two current force extremes."""
        body = self.body
        # The candidate set is built anew from this task, data and model pair.
        delta = models[0] - models[1]
        n = body.n

        def disagree(z):
            return body.forces(z, body.forward(z))[0] @ delta

        gradient = np.array(
            [
                (disagree(q + 0.0001 * v)[worst] - disagree(q - 0.0001 * v)[worst])
                / 0.0002
                for v in np.eye(n)
            ]
        )
        gradient /= max(abs(gradient).max(), 1e-9)
        base = 0.6 * q + 0.17 * prev
        _, _, vh = np.linalg.svd(
            self.X * self.rad[None, :] / self.d[:, None], full_matrices=False
        )
        null = vh[-1, n:]
        null = null / max(abs(null).max(), 1e-9)

        def candidates():
            for u in [
                gradient,
                null,
                np.sign(delta[n:]),
                np.cos(np.arange(n) + len(self.y)),
            ]:
                for sign in [-1, 1]:
                    yield np.clip(base + sign * 0.285 * u, -0.67, 0.67)
            yield 0.63 * q

        def score(z):
            matrix, b = body.forces(z, body.forward(z))
            contrast = abs(matrix @ delta) / (b + body.lim.hold)
            # Penalize long detours. Avoid a disguised reading at the requested pose.
            travel = norm(z - prev) + norm(q - z)
            return (max(contrast) + np.mean(contrast)) / (1.0 + travel)

        zs = [z for z in candidates() if max(abs(q - z)) > 0.08]
        return max(zs, key=score)


@dataclass
class Action:
    command: np.ndarray
    feed: np.ndarray | None
    info: dict


class Policy:
    def __init__(self, f0, tips, goal, lim, mode="active"):
        self.f0 = f0
        self.tips = tips
        self.goal = goal
        self.lim = lim
        self.mode = mode
        self.frames = []
        self.n = len(f0.q)
        self.body = None
        self.fit = None
        self.target = None
        self.count = None
        # Reproducible design randomness independent of the hidden body.
        self.rng = np.random.default_rng(3407)
        self.angles = (self.rng.permutation(self.n) + 0.27) * np.pi / self.n
        self.angles += np.pi * self.rng.integers(0, 2, self.n)
        self.amplitude = float(
            np.clip(0.145 + 0.32 * norm(goal - f0.p[tips]).max(), 0.16, 0.265)
        )

    def next(self):
        k = len(self.frames)
        n = self.n
        if self.mode == "serial" and k < n:
            return Action(0.25 * np.eye(n)[k], None, {"phase": "serial"})
        if k == 0:
            return Action(
                self.amplitude * np.cos(self.angles), None, {"phase": "start"}
            )
        if k == 1:
            first = self.frames[0]
            dx = first.p[self.tips] - self.f0.p[self.tips]
            go = self.goal - self.f0.p[self.tips]
            scalar = float(
                np.clip(np.sum(dx * go) / max(np.sum(dx**2), 1e-9), -0.65, 0.80)
            )
            guess = self.amplitude * np.sin(self.angles) + scalar * first.q
            q = guess + self.rng.uniform(-0.004, 0.004, n)
            return Action(q, None, {"phase": "steer", "secant": scalar})
        body, stats = detect(self.f0, self.frames, self.lim)
        if body is None:
            if k >= max(6, n if self.mode == "serial" else 0):
                return Action(None, None, dict(phase="ambiguous", **stats))
            return Action(
                self.rng.uniform(-0.31, 0.31, n), None, dict(phase="resolve", **stats)
            )
        self.body = body
        if self.count is None:
            self.count = k
        prev = self.frames[-1].q
        q = targets(body, self.tips, self.goal, prev)
        state = body.forward(q)
        reach = float(max(norm(state[0][self.tips] - self.goal) + state[3][self.tips]))
        A, geom = body.forces(q, state)
        ev = Evidence(body, self.frames)
        self.fit = ev
        self.target = q
        low, high, models = ev.intervals(A)
        ff = (low + high) / 2
        radii = (high - low) / 2 + geom
        bound = float(radii.max())
        j = int(radii.argmax())
        ok = reach <= self.lim.reach and bound <= self.lim.force
        info = dict(
            **stats,
            reach=reach,
            bound=bound,
            geom=float(geom.max()),
            worst=j,
            certified=bool(ok),
        )
        if ok or self.mode == "commit":
            return Action(q, ff, dict(phase="execute", **info))
        if k >= max(7, n + 1 if self.mode == "serial" else 0):
            return Action(None, None, dict(phase="insufficient", **info))
        z = ev.probe(q, prev, j, models[j])
        if self.mode == "random":
            z = self.rng.uniform(-0.32, 0.32, n)
        return Action(z, None, dict(phase="discriminate", **info))
