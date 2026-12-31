"""Plan the next movement from uncertainty at a pickup and a destination."""

import numpy as np
from scipy.interpolate import CubicSpline

from sweep.weak import Windowed
from tray.policy import posture

from .identify import blocks, discover, fit


def excitation(n):
    rng = np.random.default_rng(4552)
    omega = 2 * np.pi * rng.uniform(0.65, 7.85, (14, n))
    phase = rng.uniform(-np.pi, np.pi, (14, n))
    amp = 0.027 * (6 / (omega / 6.283 + 3)) ** 0.5

    def f(t):
        a = t * omega + phase
        return (amp * np.sin(a)).sum(0), (omega * amp * np.cos(a)).sum(0)

    return f


def refine(b, q, p, order):
    axes = np.argsort(b.motors)[list(order)]
    w = b.w[axes]
    c = np.cross(w, b.v[axes]) / np.sum(w * w, axis=1)[:, None]
    return fit(q, p, order, w, c, b.start.p[-1])


def neighbors(b):
    order = tuple(b.motors)
    yield order
    for j in range(len(order) - 1):
        yield (*order[:j], order[j + 1], order[j], *order[j + 2 :])


def extend(sol, q, p):
    trials = []
    seen = set()
    for b, _, _, _ in sol[:2]:
        for order in neighbors(b):
            if order not in seen:
                seen.add(order)
                trials.append((*refine(b, q, p, order), len(trials) + 1))
    return sorted(trials, key=lambda a: a[1])


def model(q, u, p, previous=None):
    # Only fit dynamics to the visually competitive proposals.
    z = q[::40]
    options = discover(z, p) if previous is None else extend(previous, z, p)
    entries = []
    for b, rms, worst, rank in options[:3]:
        if rms > max(90.0e-6, 1.4 * options[0][1]):
            break
        dyn = Windowed(b, q, u)
        score = (rms / 50.0e-6) ** 2 + (dyn.rms / 0.02) ** 2
        entries.append((score, b, dyn, rms, worst, rank))
    _, b, dyn, rms, worst, rank = min(entries, key=lambda a: a[0])
    margin = min(r for other, r, _, _ in options if other.motors != b.motors)
    diag = {
        "order": b.motors,
        "rank": rank,
        "tip": rms,
        "max": worst,
        "other": margin,
        "effort": dyn.rms,
        "visual": options[0][0].motors,
        "gains": b.gains,
    }
    shortlist = sorted(options, key=lambda a: a[0].motors != b.motors)
    return b, dyn, diag, shortlist


def coordinates(b):
    c = np.cross(b.w, b.v) / np.sum(b.w * b.w, axis=1)[:, None]
    return np.r_[b.start.p[-1], b.w.ravel(), c.ravel()]


def design(b, observed, pickup, destination):
    x = coordinates(b)
    n = b.n

    def jac(q, offset=0.0):
        state = x.copy()
        state[:3] += offset
        _, j, _, g = blocks(state, q[:, b.motors])
        return j.reshape(-1, len(x)), g

    a, g = jac(observed)
    info = a.T @ a + g.T @ g + 1.0e-10 * np.eye(len(x))
    pre = posture(b, n, np.zeros(n), pickup, [0.0, 0.0])
    try:
        post = posture(b, n, pre, destination, [0.0, 0.0])
    except ValueError:
        post = pre
    poses = np.array([pre, post])
    # Virtual points penalize uncertainty in tray attitude as well as position.
    task = np.vstack(
        [jac(poses, r)[0] for r in (np.zeros(3), [0.12, 0.0, 0.0], [0.0, 0.12, 0.0])]
    )

    def risk(matrix):
        return 50.0e-6 * np.sqrt(
            max(0.0, np.sum(task.T * np.linalg.solve(matrix, task.T)) / 6)
        )

    return pre, jac, info, risk


def choose(b, q, pickup, destination, stage, diagnosis):
    pre, jac, info, risk = design(b, q[::40], pickup, destination)
    current = risk(info)
    diagnosis.update(risk=current)
    start = q[-1]
    # The first detour leaves the multisine with a finite measured velocity.
    velocity = (q[-1] - q[-5]) / 0.002
    gen = np.random.default_rng(410 + stage)
    candidates = []
    for i in range(24):
        y = gen.uniform(-1, 1, (4, b.n))
        y = 0.37 * y / np.sqrt(np.mean(y * y, axis=1))[:, None] * 0.58
        mid = np.clip(y + 0.35 * pre, -0.47, 0.47)
        path = CubicSpline(
            np.linspace(0, 1.4, 6),
            np.vstack([start, mid, 0.72 * pre]),
            bc_type=((1, velocity), (1, np.zeros(b.n))),
        )
        a, _ = jac(path(np.arange(1, 71) * 0.02))
        candidates.append((risk(info + a.T @ a), i, path))
    best = min(candidates)
    diagnosis.update(next_risk=best[0], choice=best[1], default_risk=candidates[0][0])
    return best[2], candidates[0][2]


def ready(d):
    """Empirical abstention rule, not a confidence interval."""
    return bool(
        d["tip"] <= 60e-6
        and d["other"] >= 85e-6
        and d["effort"] <= 0.007
        and d["risk"] <= 98e-6
        and min(d["gains"]) > 0.55
        and max(d["gains"]) < 1.45
    )
