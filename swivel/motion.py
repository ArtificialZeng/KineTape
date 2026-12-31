"""Read cargo turning through upstream motors while the flange translates."""

import numpy as np

from compass.policy import bands
from tray.moving import WINDOW


def rotate(x, y):
    return float(np.arctan2(x[0] * y[1] - x[1] * y[0], x @ y))


def shift(s, plan, start, end, ticks, ramp):
    a = s.b
    a.origin = a.ticks

    def wave(t):
        x = min(1.0, t / ramp)
        pos = start + (end - start) * (x**3 * (10 + x * (-15 + 6 * x)))
        speed = (end - start) * 30 * x**2 * (x - 1.0) ** 2 / ramp
        p = np.zeros(len(a.hide))
        v = p.copy()
        p[a.hide] = pos
        v[a.hide] = speed
        return p, v

    a.aux = wave
    s.execute(plan, ticks, len(s.u) - a.begin)


def read(s, law, first, tare):
    a = s.b
    Q = np.array(a.allq[-WINDOW - 1 :])
    U = np.array(a.allu[-WINDOW:])
    H, b, scale, *_ = bands(law, first, Q[:, a.ix], U[:, a.ix] - tare)
    new = np.linalg.lstsq(H / scale[:, None], b / scale, rcond=None)[0]
    delta = np.mean(Q[-40:], axis=0) - a.rest
    return delta[a.hide], rotate(first.local, new), new, Q, U
