"""Choose an intermediate reach by the remaining uncertainty in the requested pose."""

from dataclasses import dataclass

import numpy as np

from tare.goal import ANGLE, TOL, command

from .fit import Evidence, initial
from .measure import measure, reach


@dataclass
class Pickup:
    model: Evidence
    estimate: object
    first: object
    parent: np.ndarray
    gain: np.ndarray
    B: object
    goal: tuple
    original: np.ndarray
    q: np.ndarray


def identify(a, b, u, v, start, velocity, height):
    f, parent, r, k, _, B = initial(a, b, u, v)
    goal = start, velocity, height
    model = Evidence(B, f, r)
    h = model.solve()
    return Pickup(
        model, h, f, parent, k, B, goal, command(f, *goal), command(h.f, *goal)
    )


def alternatives(p, count=12):
    # Equal broken-line distance in motor coordinates, halfway along the chord.
    # Remove the predicted first-order vertical component of the excursion.
    o = p.model.o
    f = p.estimate.f
    d = p.q[o]
    H = np.stack([d, f.P @ f.up])
    P = np.eye(len(o)) - np.linalg.pinv(H) @ H
    dirs = np.random.default_rng(10187).normal(size=(count, len(o))) @ P
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    radius = min(0.24, max(0.11, np.linalg.norm(d) * 0.7))
    mid = d * 0.5
    return mid + radius * dirs


def proposal(p):
    h = p.estimate
    _, E = h.aim(p.q, *p.goal)
    E[:3] /= TOL
    E[3:] /= ANGLE
    choices = alternatives(p)
    cov = E @ h.L @ E.T
    risk = []
    for q in choices:
        _, J, V = h.predict(q)
        S = V + J @ h.L @ J.T + np.eye(len(J)) * 0.05**2
        C = J @ h.L @ E.T
        risk.append(float(np.trace(cov - C.T @ np.linalg.solve(S, C)) / np.trace(cov)))
    return choices, risk


def verdict(p, h, q):
    delta, J = h.aim(q, *p.goal)
    R = J @ h.L @ J.T
    noise = max(h.rms, p.model.noise)
    pos = (np.linalg.norm(delta[:3]) + 3.0 * noise * np.sqrt(np.trace(R[:3, :3]))) / TOL
    angle = (
        np.linalg.norm(delta[3:]) + 3.0 * noise * np.sqrt(np.trace(R[3:, 3:]))
    ) / ANGLE
    ev = np.linalg.eigvalsh(h.f.I)
    ok = (
        ev[0] > 1e-5
        and ev[2] < 1.18 * (ev[0] + ev[1])
        and np.max(np.linalg.norm(h.f.W, axis=1)) <= 1.8
    )
    return {
        "position": float(pos),
        "angle": float(angle),
        "physical": bool(ok),
        "pass_gate": bool(ok and max(pos, angle) <= 1.0),
    }


def visit(p, waypoint, read):
    m = p.model
    d = np.zeros(len(p.q))
    d[m.o] = waypoint
    ref = reach(np.zeros_like(d), d)
    log = read(ref)
    pt = measure(log, ref, p.gain, p.B, m)
    expected, J, V = p.estimate.predict(pt.q)
    err = pt.delta - expected
    S = V + J @ p.estimate.L @ J.T + np.diag(pt.std**2)
    surprise = float(
        np.sqrt(err @ np.linalg.solve(S, err) / len(err)) / max(p.estimate.rms, m.noise)
    )
    h = m.solve([pt])
    q = command(h.f, *p.goal)
    return q, h, verdict(p, h, q), ref, log, pt, expected, surprise
