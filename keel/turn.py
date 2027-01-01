"""One uninterrupted positive stroke. Controller with no robot or simulator imports."""

from math import acos, cos, pi

LIMIT = 1.2
RAMP = 0.02
TOL = pi / 360
PAD = 1.0e-11


def interval(readings, h, eps, lower, upper):
    """Intersect A=1+2*cos(rate*h) with two scalar strip inequalities."""
    a, b, c, d = readings
    outer, inner = d - a, c - b
    lo = 1 + 2 * cos(h * upper)
    hi = 1 + 2 * cos(h * lower)
    if not (0 < h * upper <= pi / 2):
        raise ValueError("frequency outside monotone branch")
    for slope, offset in (
        (inner + 2 * eps, outer - 2 * eps),
        (2 * eps - inner, -outer - 2 * eps),
    ):
        # slope * A >= offset
        if slope > 0:
            lo = max(lo, offset / slope)
        elif slope < 0:
            hi = min(hi, offset / slope)
        elif offset > 0:
            return None
    if lo > hi + PAD:
        return None

    def invert(y):
        return acos(min(1.0, max(-1.0, (y - 1) * 0.5))) / h

    return max(lower, invert(hi + PAD) - PAD), min(upper, invert(lo - PAD) + PAD)


def stroke(before, after, goal, eps, read):
    if not (0 < goal <= 2.1 and goal > 2 * LIMIT * RAMP and eps >= 0):
        raise ValueError("outside study")
    changes = [abs(a - b) for a, b in zip(before, after, strict=True)]
    k = max(range(len(changes)), key=changes.__getitem__)
    if changes[k] <= 2 * eps + PAD:
        return {"reason": "support", "track": [], "port": None, "end": 0.0}
    step = (goal / LIMIT - 2 * RAMP) / 12
    out = {"port": k, "step": step, "track": [], "end": 0.0, "reason": "uncertain"}
    lo, hi = 0.0, LIMIT
    y = []
    for i in range(25):
        q = RAMP + step * i
        # Retain enough room to brake at the largest still admissible rate.
        if (q + RAMP) * hi > goal + PAD:
            break
        y.append(float(read(k, q)))
        out["end"] = q + RAMP
        for gap in range(1, i // 3 + 1):
            h = step * gap
            if h * hi > pi / 2:
                continue
            samples = [y[i - j * gap] for j in (3, 2, 1, 0)]
            bounds = interval(samples, h, eps + PAD, lo, hi)
            if bounds is None or bounds[0] > bounds[1]:
                out["reason"] = "inconsistent"
                out["track"].append([q, y[-1], None, None])
                return out
            lo, hi = bounds
        out["track"].append([q, y[-1], lo, hi])
        if hi <= 0:
            break
        worst = goal * (hi - lo) / (lo + hi)
        end = 2 * goal / (lo + hi)
        if worst <= TOL - PAD and end >= q + RAMP - PAD:
            out.update(reason="commit", end=end, bound=worst)
            break
    return out
