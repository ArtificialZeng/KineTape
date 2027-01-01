"""Eliminate constant drag and inertia coefficients from a nonuniform stroke."""

from math import acos, cos, pi

import numpy as np

from .turn import LIMIT, PAD, RAMP, TOL


def compatible(Y, step, eps, lo, hi, bins=256):
    """Outer hull for six triples (current, speed, acceleration)."""
    Y = np.asarray(Y)
    if Y.shape != (6, 3) or not 0 < hi * step <= pi / 2:
        raise ValueError("expect six samples on a monotone branch")
    inner = Y[2:5] - Y[1:4]
    A = Y[3:] - Y[:3] - 3 * inner
    B = -inner
    n0 = np.cross(A[:, 1], A[:, 2])
    n1 = np.cross(A[:, 1], B[:, 2]) + np.cross(B[:, 1], A[:, 2])
    n2 = np.cross(B[:, 1], B[:, 2])
    # n(x)^T (A+xB) current residual. x=2*cos(rate*step)-2.
    p, q, r, t = (
        n0 @ A[:, 0],
        n1 @ A[:, 0] + n0 @ B[:, 0],
        n2 @ A[:, 0] + n1 @ B[:, 0],
        n2 @ B[:, 0],
    )
    edges = np.linspace(2 * cos(hi * step) - 2, 2 * cos(lo * step) - 2, bins + 1)
    x = (edges[1:] + edges[:-1]) / 2
    radius = (edges[1:] - edges[:-1]) / 2
    val = np.abs(p + x * (q + x * (r + x * t)))
    dev = radius * (
        np.abs(q + x * (2 * r + 3 * t * x))
        + radius * (np.abs(r + 3 * t * x) + radius * abs(t))
    )

    def envelope(a, b, c, d):
        return np.abs(a + x * (b + x * (c + x * d))) + radius * (
            np.abs(b + x * (2 * c + 3 * d * x))
            + radius * (np.abs(c + 3 * d * x) + radius * abs(d))
        )

    # Coefficients of the six individual current errors.
    u = [-1.0, 3.0, -3.0, 1.0]
    v = [0.0, 1.0, -1.0, 0.0]
    a = np.convolve(n0, u)
    b = np.convolve(n1, u) + np.convolve(n0, v)
    c = np.convolve(n2, u) + np.convolve(n1, v)
    d = np.convolve(n2, v)
    allowance = sum(envelope(*s) for s in zip(a, b, c, d, strict=True))
    pad = PAD * (1 + np.linalg.norm(A) + np.linalg.norm(B)) ** 3
    good = np.flatnonzero(val <= dev + eps * allowance + pad)
    if not len(good):
        return None
    return max(lo, acos(1 + edges[good[-1] + 1] / 2) / step - PAD), min(
        hi, acos(1 + edges[good[0]] / 2) / step + PAD
    )


def select(before, after, goal, eps, read):
    changes = np.abs(np.array(before) - after)
    k = int(np.argmax(changes))
    track = []
    if changes[k] <= 2 * eps + PAD:
        return {"port": None, "reason": "support", "track": [], "end": 0.0}
    lo, hi = 0.0, LIMIT
    step = (goal / LIMIT - 2 * RAMP) / 15
    out = {"port": k, "track": track, "end": 0.0, "reason": "uncertain"}
    for i in range(32):
        s = RAMP + i * step
        if hi * (s + RAMP) > goal + PAD:
            break
        y, v, a = read(k, s)
        track.append([s, y, v, a])
        out["end"] = s + RAMP
        for gap in range(1, i // 5 + 1):
            samples = [track[i - j * gap][1:4] for j in (5, 4, 3, 2, 1, 0)]
            interval = compatible(samples, gap * step, eps, lo, hi)
            if interval is None:
                out["reason"] = "inconsistent"
                return out
            lo, hi = interval
        track[-1].extend([lo, hi])
        if hi <= 0:
            break
        bound = goal * (hi - lo) / (hi + lo)
        end = 2 * goal / (lo + hi)
        if bound <= TOL - PAD and end >= s + RAMP - PAD:
            out.update(reason="commit", end=end, bound=bound)
            break
    return out
