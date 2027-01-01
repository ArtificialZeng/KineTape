"""Fit the mechanical tree and integrate the yaw law over each free segment."""

from dataclasses import dataclass

import numpy as np
from scipy.linalg import solveh_banded

from catfall.connection import features
from catfall.motion import HZ
from cove.identify import change_point, empty, locate
from cove.motion import survey
from cove.paths import inverse
from cove.policy import HMAX, HMIN, position
from cove.refine import joint
from moor.plan import xy
from sounding.policy import Knowledge
from spindle.policy import Wait


def integral(obs):
    """Accumulate the one-form along the observed path, remove one unknown origin."""
    a, b, c, d = obs[:-3], obs[1:-2], obs[2:-1], obs[3:]
    f = features(b, (-2 * a - 3 * b + 6 * c - d) / 6)
    f += 4 * features((-a + 9 * b + 9 * c - d) / 16, (a - 27 * b + 27 * c - d) / 24)
    f += features(c, (a - 6 * b + 3 * c + 2 * d) / 6)
    path = np.cumsum(f / 6, axis=0)
    return (path - path.mean(0))[::4]


@dataclass
class Fit:
    root: object
    idx: int
    obs: np.ndarray
    acc: np.ndarray
    model: Knowledge
    weight: float


def event(e, k, obs, acc, t):
    # Find the velocity jump that fits all three channels, including its sign.
    if t < 76 or t + 77 > len(obs):
        return t
    start = t - 76
    x = obs[start : t + 77]
    a = acc[start : t + 75]
    rot = np.exp(1j * x[:, 0])
    base = rot * (
        k.body.center
        + k.body.delta
        + x[:, 1:] @ (k.body.slopes + k.body.delta * k.law.cargo)
    )
    shift = k.body.delta * rot * (1 + x[:, 1:] @ k.law.cargo)
    indices = np.arange(45, 108)
    y = base[:, None] - np.where(
        np.arange(len(x))[:, None] > indices, shift[:, None] - shift[indices], 0
    )
    residual = HZ**2 * np.diff(y, n=2, axis=0) - rot[1:-1, None] * (a[:, None] - e.bias)
    sigma = np.median(abs(np.diff(obs[:80], n=4, axis=0))) / (0.67449 * np.sqrt(70))
    r = (np.linalg.norm(e.w) * sigma * HZ**2 / (0.12 * np.sqrt(sigma / 1e-5))) ** 2
    band = np.repeat([[1 + 6 * r], [-4 * r], [r]], len(a), axis=1)
    cost = (residual.conj() * solveh_banded(band, residual, lower=True)).sum(0).real
    return start + int(indices[cost.argmin()])


def update(fit, extra):
    k = fit.model
    obs = np.vstack([fit.obs] + [v[0] for v in extra])
    acc = np.concatenate([fit.acc] + [v[1] for v in extra])
    law, body = joint(
        fit.root,
        k.law,
        k.body,
        obs,
        acc,
        fit.idx,
        angular=lambda x: integral(x) / fit.weight,
    )
    return Knowledge(law, body, k.pickup, obs[-1], len(obs) / HZ)


def discrepancy(a, b, goal, turn):
    """Bound the endpoint disagreement over every turn heading and latent ratio."""
    if a.body.site != b.body.site or np.any(a.body.parent != b.body.parent):
        raise Wait("tree")
    if (a.body.h is None) != (b.body.h is None):
        raise Wait("scale")
    p = inverse(b.law.cargo)
    heading = b.pickup[0] + np.linspace(0, turn, 17)
    rot = np.exp(1j * heading)
    ratio_pairs = (
        [(HMIN, HMIN), (HMAX, HMAX)] if b.body.h is None else [(a.body.h, b.body.h)]
    )
    worst = 0.0
    for h, j in ratio_pairs:
        z = (position(b) + goal / j) / b.body.delta
        q = xy(z / rot - 1) @ p.T
        pred = h * (a.body.delta * rot * (1 + q @ a.law.cargo) - position(a))
        # For q=P[exp(-i angle) z - 1], the error is quadratic in exp(i angle).
        u, v = a.law.cargo @ p
        linear = 1 - u
        quadratic = 0.5 * (u + 1j * v) * z.conjugate()
        curvature = h * abs(a.body.delta) * (abs(linear) + 4 * abs(quadratic))
        margin = curvature * (turn / 16) ** 2 / 8
        worst = max(worst, max(abs(pred - goal)) + margin)
    return float(worst)


def discover(n, goal, turn, read, log, checkpoint=None):
    commands = survey(n, 0.019)
    obs, acc = read(commands[: 4 * HZ])
    e = empty(obs, acc, commands[: 4 * HZ])
    sigma = np.median(abs(np.diff(obs[: HZ // 5], n=4, axis=0))) / (
        0.67449 * np.sqrt(70)
    )
    weight = float(np.clip(sigma / 1e-5, 1, 10) ** 1.05 * 18)
    log.update(weight=weight, history=[])
    previous = None
    idx = None
    for sec in range(8, 13):
        y, z = read(commands[len(obs) : sec * HZ])
        obs, acc = np.vstack((obs, y)), np.r_[acc, z]
        item = {"sec": sec}
        log["history"].append(item)
        try:
            if idx is None:
                coarse, signal, _ = change_point(e, obs[4 * HZ :], acc[4 * HZ :])
                idx = coarse + 4 * HZ
                log.update(rough=idx, contrast=signal)
            if idx >= len(obs) - HZ // 2:
                raise Wait("coverage")
            law, body = locate(e, obs[idx:], acc[idx:])
            law, body = joint(
                e, law, body, obs, acc, idx, angular=lambda x: integral(x) / weight
            )
            k = Knowledge(law, body, obs[idx], obs[-1], sec)
            if previous is None and signal < 3.8:
                corrected = event(e, k, obs, acc, idx)
                if corrected != idx:
                    idx = corrected
                    law, body = joint(
                        e,
                        law,
                        body,
                        obs,
                        acc,
                        idx,
                        angular=lambda x: integral(x) / weight,
                    )
                    k = Knowledge(law, body, obs[idx], obs[-1], sec)
            if body.h is not None and not 1 < body.h < 8:
                raise Wait("fraction")
            old, previous = previous, k
            if old is None:
                raise Wait("repeat")
            error = discrepancy(old, k, goal, turn)
            item["disagreement"] = error
            if checkpoint is not None and sec == 9:
                checkpoint(Fit(e, idx, obs, acc, k, weight))
            if error > 0.00024 and sec < 12:
                raise Wait("extend")
            item["state"] = "budget" if error > 0.00024 else "stable"
            log.update(event=idx, site=body.site, parent=body.parent.tolist())
            return Fit(e, idx, obs, acc, k, weight)
        except Wait as ex:
            item["state"] = str(ex)
    raise Wait("identification")
