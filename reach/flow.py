"""Causal reaching from concurrent port readings and a single measured position."""

import numpy as np

from fingertip.identify import blocks
from fingertip.policy import coordinates, model, refine
from sweep.weak import Windowed
from tray.policy import geometry, posture


class Sensitivity:
    """Information contributed by the next position about the level tray task."""

    def __init__(self, body, z, pickup, drop):
        self.body = body
        self.state = coordinates(body)
        j, g = self.rows(z)
        self.P = np.linalg.inv(j.T @ j + g.T @ g + 1.0e-10 * np.eye(len(self.state)))
        q0 = posture(body, body.n, np.zeros(body.n), pickup, [0.0, 0.0])
        q1 = posture(body, body.n, q0, drop, [0.0, 0.0])
        self.T = np.vstack(
            [
                self.rows(np.array([q0, q1]), r)[0]
                for r in ([0.0, 0.0, 0.0], [0.12, 0.0, 0.0], [0.0, 0.12, 0.0])
            ]
        )
        self.scale = float(np.sum(self.T * (self.T @ self.P)))
        self.risk = 50.0e-6 * np.sqrt(max(0.0, self.scale) / 6)

    def rows(self, q, offset=0.0):
        x = self.state.copy()
        x[:3] += offset
        _, j, _, g = blocks(x, q[:, self.body.motors])
        return j.reshape(-1, len(x)), g

    def update(self, new):
        j, _ = self.rows(new)
        p = j @ self.P
        self.P = self.P - p.T @ np.linalg.solve(np.eye(len(p)) + p @ j.T, p)
        self.P = (self.P + self.P.T) / 2
        self.scale = float(np.sum(self.T * (self.T @ self.P)))

    def reduction(self, candidates):
        j, _ = self.rows(candidates)
        h = j.reshape(len(candidates), 3, -1)
        w = h @ self.P
        link = w @ self.T.T
        gain = np.linalg.solve(np.eye(3) + w @ h.swapaxes(1, 2), link)
        return np.sum(gain * link, axis=(1, 2)) / max(self.scale, 1.0e-12)


def reach(q, points, pickup, drop, tick, sense=None, greedy=False):
    """Sample the unknown response, then choose a waypoint in the same reach."""
    n = q.shape[1]
    a, b = np.triu_indices(n)

    def phi(x):
        return np.column_stack((x, x[:, a] * x[:, b] / (1 + (a == b))))

    X = phi(q)
    reg = 0.0015
    P = np.linalg.inv(X.T @ X + reg**2 * np.eye(X.shape[1]))
    beta = P @ X.T @ (points - points[0])
    eye = np.eye(n)
    now = q[-1]
    D = np.vstack(
        [eye, (eye[a] * now[b, None] + eye[b] * now[a, None]) / (1 + (a == b))[:, None]]
    )
    rng = np.random.default_rng(209 + tick)
    J = (
        beta.T @ D
        + 0.25 * reg * rng.normal(size=(3, n)) @ np.linalg.cholesky(D.T @ P @ D).T
    )
    spread = 0.102
    if sense is not None:
        J = geometry(sense.body, n, now)[2]
        spread = 0.16
    right = J.T @ np.linalg.inv(J @ J.T + 0.035**2 * np.eye(3))
    null = eye - right @ J
    x0 = now + right @ (pickup - points[-1])
    trials = rng.normal(size=(144, n))
    alt = trials @ null - 0.55 * now @ null
    if sense is not None:
        # Trying to stay exactly in the null space cannot constrain every
        # yaw. Permit a transverse component along the forthcoming transfer.
        transfer = right @ (drop - pickup)
        alt[1:72] += (
            rng.uniform(-0.62, 0.62, (71, 1))
            * transfer
            / max(np.linalg.norm(transfer), 1.0e-8)
        )
        alt[72:] += trials[72:] @ (right @ J) * 0.25
    alt /= np.maximum(1.0e-8, np.linalg.norm(alt, axis=1, keepdims=True))
    alt[0] = 0.0
    alt *= spread * np.sqrt(n) * rng.uniform(0.45, 1, (len(alt), 1))
    delta = x0 + alt - now
    delta /= np.maximum(1, np.max(np.abs(delta), axis=1, keepdims=True) / spread)
    x = np.clip(now + delta, -2.0 * spread, 2.0 * spread)
    feats = phi(x)
    predicted = feats @ beta + points[0]
    if sense is not None:
        predicted = blocks(sense.state, x[:, sense.body.motors])[0]
    cost = np.linalg.norm(predicted - pickup, axis=1) ** 2 + 0.0005 * np.sum(
        x * x, axis=1
    )
    # The greater the requested transfer, the greater the value of its calibration.
    scale = np.clip(0.25 * np.linalg.norm(drop - pickup), 0.015, 0.026)
    if not greedy:
        gain = np.log1p(np.sum((feats @ P) * feats, axis=1))
        if sense is not None:
            gain = 0.52 * gain + 9 * sense.reduction(x)
            scale *= 1.65
        cost -= scale**2 * gain
    return x[np.argmin(cost)]


def segment(start, end, when, duration):
    def wave(t):
        x = (t - when) / duration
        return start + (end - start) * x * x * (3 - 2 * x), (end - start) * 6 * x * (
            1 - x
        ) / duration

    return wave


def repair(body, z, p):
    """Rank single-port reinsertions by linearized fit before nonlinear refinement."""
    x = coordinates(body)
    order = tuple(body.motors)
    alternatives = {}
    for i, k in enumerate(order):
        for j in range(len(order)):
            if i == j:
                continue
            seq = list(range(len(order)))
            seq.insert(j, seq.pop(i))
            candidate = tuple(order[m] for m in seq)
            if candidate in alternatives:
                continue
            axes = x[3:].reshape(2, len(order), 3)[:, seq]
            y, d, _, g = blocks(np.r_[x[:3], axes.ravel()], z[:, candidate])
            a = d.reshape(-1, len(x))
            r = (p - y).ravel()
            dx = np.linalg.solve(a.T @ a + g.T @ g + 1.0e-6 * np.eye(len(x)), a.T @ r)
            alternatives[candidate] = np.linalg.norm(r - a @ dx)
    for candidate in sorted(alternatives, key=alternatives.get)[:5]:
        yield refine(body, z, p, candidate)


def update(q, u, p, pickup, drop, previous=None):
    z = q[::40]
    b, law, d, choices = model(q, u, p, previous)
    if d["tip"] > 60.0e-6 or law.rms > 0.018:
        for _ in range(2):
            tried = list(repair(b, z, p))
            other, rms, worst = min(tried, key=lambda r: r[1])
            if rms >= d["tip"] * 0.97:
                break
            b = other
            law = Windowed(b, q, u)
            choices = [(b, rms, worst, 0)] + [
                r for r in choices if r[0].motors != b.motors
            ]
            second = min(
                r[1]
                for r in choices[1:]
                + [(*r, 0) for r in tried if r[0].motors != b.motors]
            )
            d.update(
                order=b.motors,
                rank=0,
                tip=rms,
                max=worst,
                other=second,
                effort=law.rms,
                gains=b.gains,
            )
            if rms <= 60.0e-6:
                break
    try:
        sensitivity = Sensitivity(b, z, pickup, drop)
        d["risk"] = sensitivity.risk
    except (ValueError, np.linalg.LinAlgError):
        d["risk"] = None
        sensitivity = None
    good = d["tip"] <= 60.0e-6 and min(d["gains"]) > 0.56 and max(d["gains"]) < 1.40
    d["ready"] = bool(
        good
        and d["risk"] is not None
        and d["risk"] <= 0.00026
        and d["other"] > 0.000069
        and d["effort"] <= 0.0065
    )
    return b, law, d, choices, sensitivity if good else None
