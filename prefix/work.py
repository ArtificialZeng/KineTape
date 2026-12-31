"""Two reference lifts, then stream only matched joint angles and measured moments."""

import numpy as np

GRID = tuple(i / 20 for i in range(2, 19))
START = 0.05
END = 0.95
LOW, HIGH = 200.0, 600.0


def chord(refs):
    """Reference-only phase coordinate. No clock or query endpoint needed."""
    endpoints = []
    for q, _ in refs:
        distance = np.linalg.norm(q - q[:20].mean(axis=0), axis=1)
        top = np.convolve(distance, np.ones(24) / 24, "valid").argmax()
        j = np.flatnonzero(distance[:top] < 0.05 * distance[top])[-1]
        endpoints.append((q[j - 24 : j].mean(0), q[top : top + 24].mean(0)))
    origin, top = np.mean(endpoints, axis=0)
    v = top - origin
    return origin, v / (v @ v)


def crossings(axis, samples):
    """Emit (phase, row, angle, moment, work) on each first upcrossing."""
    origin, direction = axis
    levels = iter((START, *GRID, END))
    nxt = next(levels)
    work = 0.0
    q = t = prev = None
    for i, (x, u) in enumerate(samples):
        s = (x - origin) @ direction
        if i == 0:
            if s >= nxt:
                return
        else:
            while s >= nxt:
                f = (nxt - prev) / (s - prev)
                y, v = q + f * (x - q), t + f * (u - t)
                yield nxt, i, y, v, work + (v + t) @ (y - q) / 2
                nxt = next(levels, None)
                if nxt is None:
                    return
            work += (u + t) @ (x - q) / 2
        q, t, prev = x, u, s


def cap(a, b):
    return (b[2] - a[2]) @ (a[3] + b[3]) / 2


def gap(a0, a, b0, b, close=True):
    """Work on B less work on A, optionally including virtual end segments."""
    delta = (b[4] - b0[4]) - (a[4] - a0[4])
    return delta + (cap(a0, b0) - cap(a, b) if close else 0.0)


def grams(r):
    return LOW + (HIGH - LOW) * r


def bracket(lo, hi, x, y, d, allowance):
    """Common scale r for 0->query and 1->query given full-scale contrast d."""
    for bias, obs in ((0.0, x), (1.0, y)):
        if abs(d) < 1e-10:
            if abs(obs) > allowance:
                return 1.0, 0.0
            continue
        mid, rad = bias + obs / d, allowance / abs(d)
        lo, hi = max(lo, mid - rad), min(hi, mid + rad)
    return lo, hi


class Reference:
    def __init__(self, light, heavy):
        self.axis = chord((light, heavy))
        self.a, self.b = [
            {p[0]: p for p in crossings(self.axis, zip(*r))} for r in (light, heavy)
        ]
        if min(max(self.a), max(self.b)) < END:
            raise ValueError("Incomplete reference")

    def predict(self, samples):
        """Yield before reading the next joint sample. No clipping or label grid."""
        a0, b0 = self.a[START], self.b[START]
        boxes = {e: (-np.inf, np.inf) for e in (0.04, 0.08, 0.16)}
        dots = np.zeros((2, 2))
        stream = crossings(self.axis, samples)
        x0 = next(stream, None)
        if x0 is None:
            return
        for x in stream:
            s, i = x[:2]
            if s > GRID[-1]:
                break
            a, b = self.a[s], self.b[s]
            d = gap(a0, a, b0, b)
            left, right = gap(a0, a, x0, x), gap(b0, b, x0, x)
            r = 0.5 * (1 + (left + right) / d) if abs(d) > 1e-10 else None
            base = gap(a0, a, b0, b, False)
            open_r = gap(a0, a, x0, x, False) / base if abs(base) > 1e-10 else None
            for j in (2, 3):
                v = b[j] - a[j]
                dots[j - 2] += ((x[j] - a[j]) @ v, v @ v)
            ratios = {
                "closed": r,
                "raw": open_r,
                "constant": 0.5,
                "position": dots[0, 0] / dots[0, 1] if dots[0, 1] else None,
                "torque": dots[1, 0] / dots[1, 1] if dots[1, 1] else None,
            }

            def future(k, s=s):
                return k[END][4] - k[s][4]

            wa, wb = future(self.a), future(self.b)
            boxes = {e: bracket(*pair, left, right, d, e) for e, pair in boxes.items()}
            yield {
                "s": s,
                "row": i,
                "d": d,
                "left": left,
                "right": right,
                "mass": {
                    k: grams(v) if v is not None else None for k, v in ratios.items()
                },
                "forecast": {
                    k: wa + v * (wb - wa) if v is not None else None
                    for k, v in ratios.items()
                },
                "bounds": {
                    str(e): tuple(map(grams, pair)) for e, pair in boxes.items()
                },
            }
