"""Two clock-only skims and a direct inverse for a unit square. Walls: R,L,T,B."""
import numpy as np
from scipy.optimize import brentq


def clock(rate, times):
    return -np.expm1(-rate * times) / rate


def identify(traces):
    def parity(rate):
        gaps = [np.diff(clock(rate, times[:5])) for times, walls in traces]
        return sum(np.log(gap[0] * gap[3] / (gap[1] * gap[2])) for gap in gaps)

    rate = brentq(parity, 0.001, 0.20, xtol=1e-15)
    normal, tangent = np.empty((2, 2)), np.empty((2, 2))
    gains, delays = [], []
    for axis, (times, walls) in enumerate(traces):
        fast = walls // 2 == axis
        assert fast[:5].all()
        ticks = clock(rate, times)
        first, second, third, fourth = np.diff(ticks[:5])
        normal[axis] = [second / third, first / second]
        launch = ticks[0] - 0.9 * first * normal[axis, 0]
        delays.append(-np.log1p(-rate * launch) / rate)
        hits = np.flatnonzero(fast)
        phase = np.cumsum(~fast)[:-1]
        decay = np.cumprod(np.where(fast, normal[axis, walls % 2], 1.0))[:-1]
        lengths = np.diff(ticks) * decay
        basis = lengths[:, None] * (phase[:, None] == np.arange(3))
        legs = np.add.reduceat(basis, hits[:-1])
        assert hits[-1] == len(times) - 1 and np.linalg.matrix_rank(legs) == 3
        speeds = np.linalg.lstsq(legs, np.ones(len(legs)), rcond=None)[0]
        gains.append(speeds[0] * (1 - rate * launch) / 9)
        tangent[1 - axis] = speeds[1:] / speeds[:-1]
    return np.r_[rate, np.mean(delays), gains, normal.ravel(), tangent.ravel()]


def plan(model, start, target, counts, signs, deadline):
    rate, delay, gain_x, gain_y, *losses = model
    normal, tangent = np.reshape(losses, (2, 4))
    events, distances = [], []
    for axis, count in enumerate(counts):
        walls = 2 * axis + (np.arange(count) + int(signs[axis] < 0)) % 2
        points = np.r_[start[axis], 1 - walls % 2, target[axis]]
        weights = np.cumprod(np.r_[1, tangent[walls] / normal[walls]])
        prefix = np.cumsum(abs(np.diff(points)) * weights)
        distances.append(prefix[-1])
        events.extend(zip(prefix[:-1] / prefix[-1], walls))
    progress, order = zip(*sorted(events))
    stretch = np.diff(np.r_[0, progress, 1]) / np.cumprod(np.r_[1, tangent[list(order)]])
    speed = signs * distances * stretch.sum() / clock(rate, deadline - delay)
    return speed / [gain_x, gain_y], tuple(map(int, order))
