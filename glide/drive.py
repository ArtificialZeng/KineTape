"""Action generation and the decision to disconnect feedback."""

import numpy as np

from nameless.refine import refine
from nameless.triangle import observe
from stranger.policy import targets

from .closure import screen
from .dynamics import Predictor

DT = 0.0005
METER = 0.00020
LIMIT = 350.0
DURATION = 0.75
HOLD = 0.20


def excursion(rng, n):
    """A continuous multisine with no joint labels. Endpoints are moving."""
    omega = (
        2 * np.pi * rng.uniform(0.60, 1.45, (3, n)) * np.array([1, 1.9, 3.4])[:, None]
    )
    amp = np.array([0.31, 0.105, 0.045])[:, None]
    phi = rng.uniform(-np.pi, np.pi, (3, n))

    def wave(time):
        z = time * omega + phi
        return np.sum(amp * np.sin(z), axis=0), np.sum(omega * amp * np.cos(z), axis=0)

    return wave


def sense(frames, target, rho):
    q, points = map(np.asarray, zip(*frames, strict=True))
    body, ids, tip, *_ = observe(
        points, q, np.zeros_like(q), target, rho, screen=screen
    )
    if rho:
        body, closure = refine(body, ids, points, q)
    else:
        closure = 0.0
    return body, ids, tip, closure


def trajectory(q, v, goal, *, order=3):
    """Semi-implicit Euler collocation. The last sample enters a static hold."""
    n = round(DURATION / DT)
    t = np.arange(n + 1)[:, None] / n
    step = t**3 * (10 + t * (-15 + 6 * t))
    slope = t * (1 - t) ** order * (1 + order * t)
    pos = q + step * (goal - q) + slope * (n * DT) * v
    pos = np.vstack([pos, np.tile(goal, (round(HOLD / DT), 1))])
    vel = np.vstack([v, np.diff(pos, axis=0) / DT])
    return pos[:-1], vel[:-1], np.diff(vel, axis=0) / DT


def plan(body, tip, goal, rows, q, v):
    end = targets(body, np.array([tip]), goal[None], q)
    path = trajectory(q, v, end)
    est = Predictor(body, rows, METER)
    grid = np.unique(
        np.r_[
            np.arange(0, len(path[0]), 25), round(DURATION / DT) - 1, len(path[0]) - 1
        ]
    )
    monitor = est.test(*(p[grid] for p in path))
    monitor["ik"] = float(np.linalg.norm(body.forward(end)[0][tip] - goal))
    monitor["peak_q"] = float(np.max(abs(path[0])))
    return end, path, est, monitor


def steer(wave, goal, start):
    """Ease the excitation toward the chosen terminal posture while collecting data."""

    def redirected(t):
        a = np.clip((t - start) / 0.36, 0, 1)
        p, r = wave(t)
        blend = 0.56 * a * a * (3 - 2 * a)
        speed = 0.56 * 6 * a * (1 - a) / 0.36
        return (1 - blend) * p + blend * goal, (1 - blend) * r + speed * (goal - p)

    return redirected


def acceptable(diag):
    return (
        diag["gap"] <= 1e-7
        and diag["width"] <= 0.055
        and diag["peak_q"] <= 0.90
        and diag["ik"] <= 0.0003
        and diag["rms"] <= 0.0015
    )


def replay(case):
    p = case["packet"]
    frames = [(np.array(q), np.array(x)) for q, x in p["frames"]]
    body, _, tip, _ = sense(frames, p["target"], case["rho"])
    end, path, est, diag = plan(
        body,
        tip,
        np.array(case["goal"]),
        p["rows"],
        np.array(p["q"]),
        np.array(p["velocity"]),
    )
    return body, end, est.forces(*path), diag
