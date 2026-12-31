"""Select a load-bearing inclination and a turn from signed port effort changes."""

import numpy as np

ETA = 0.0008
ZETA = 0.018
TARGET = 0.024
MIN_GAIN = 0.60


def allowance(turn):
    r = TARGET / abs(turn)
    if not ZETA < r < 1.0:
        raise ValueError("turn outside design range")
    return (r - ZETA) / (1.0 - ZETA * r)


def tilt(first, turn, aligned):
    arm = np.array([-first.local[1], first.local[0]])
    span = np.linalg.norm(arm)
    if span < 1.0e-6:
        raise ValueError("no estimated lever arm")
    desired = ETA / (0.90 * allowance(turn))
    size = np.clip(desired / (9.81 * first.mass * span), 0.052, 0.100)
    return size * (arm / span if aligned else np.array([1.0, 0.0]))


def decide(scale, y, turn):
    """Conditional on a common scale interval and coordinatewise effort errors."""
    c = np.abs(y)
    s = abs(scale)
    lam = allowance(turn)
    zero = c <= ETA
    possible = c + ETA >= MIN_GAIN * s * (1.0 - ZETA)
    if s < 1.0e-8 or np.any(zero == possible) or not any(possible):
        return {"reason": "support unresolved"}
    c = np.where(possible, c, 0.0)
    g = np.where(possible, y / scale, 0.0)
    best = ETA / max(c)
    lower = abs(turn) * (ZETA + best) / (1.0 + ZETA * best)
    d = {"gain": g, "best": lower}
    if best > lam:
        return dict(d, reason="angle unresolved")
    # Maximize nominal response for a unit direction within the radius budget.
    w = c.copy()
    if (lam * c - ETA) @ w < 0.0:
        lo, hi = 0.0, max(c)
        w = (c == hi).astype(float)
        for _ in range(55):
            t = (lo + hi) * 0.5
            z = np.maximum(c - t, 0.0)
            if z.sum() > 0 and (lam * c - ETA) @ z >= 0:
                hi = t
                w = z
            else:
                lo = t
    p = w / np.linalg.norm(w)
    A, B = c @ p, ETA * sum(p)
    k = turn * s * (1.0 - ZETA**2) / (A + ZETA * B)
    radius = abs(turn) * (ZETA * A + B) / (A + ZETA * B)
    q = k * p * np.sign(g)
    if max(abs(q)) > 1.0:
        return dict(d, reason="rotor travel bound")
    return dict(d, command=q, radius=radius)


def forced(scale, y, turn):
    if abs(scale) < 1.0e-8:
        raise ValueError("zero lever")
    g = y / scale
    g[abs(g) < MIN_GAIN / 2] = 0.0
    if not any(g):
        raise ValueError("no apparent output")
    q = turn * g / (g @ g)
    if max(abs(q)) > 1.0:
        raise ValueError("rotor travel bound")
    return {"gain": g, "command": q}
