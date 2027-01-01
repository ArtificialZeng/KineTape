"""One absorbing polarity switch. A negative reading excludes the high-ratio end."""

import numpy as np

from catfall.motion import HZ
from cove.policy import HMAX, HMIN
from sounding.policy import ray
from spindle.policy import Wait

from .plan import APPROACH

EPS = 0.00020
STRIDE = 4


def risk(lo, hi, d):
    return d * (hi - lo) / (hi + lo)


def budget(d, tol, e, lo=HMIN, hi=HMAX):
    """Minimum worst-case pulse count for an ordered scan with constant uncertainty."""
    if not (0 < lo <= hi and e >= 0 and d >= 0 and tol > 0):
        raise ValueError("invalid gate")
    if risk(lo, hi, d) <= tol:
        return 0
    r = (d + tol) / (d - tol)
    fixed = 2 * e * r / (r - 1)
    if fixed >= r * lo:
        return np.inf
    return int(np.ceil(np.log((hi - fixed) / (r * lo - fixed)) / np.log(r) - 1e-12))


def planned(scan, d, tol, dense):
    """Shortest ordered exposure sequence in the forecast geometry, or dense fallback."""
    full = list(range(len(scan.gain)))
    if dense:
        return full, None
    radius = EPS / scan.gain
    lower = scan.threshold - radius
    upper = np.r_[HMAX, scan.threshold + radius]
    if risk(HMIN, HMAX, d) <= tol:
        return [], True
    ratio = (d + tol) / (d - tol)
    cost = np.full(len(upper), len(upper) + 1, dtype=int)
    cost[0] = 0
    back = np.zeros(len(upper), int)
    for j in range(1, len(upper)):
        # If it fires, every surviving ratio must fit one terminal decision.
        prev = upper[:j]
        valid = np.flatnonzero(
            (prev > upper[j]) & (prev <= ratio * lower[j - 1]) & (cost[:j] < len(upper))
        )
        if len(valid):
            i = valid[np.argmin(cost[valid])]
            cost[j], back[j] = cost[i] + 1, i
    targets = np.flatnonzero((upper <= HMIN * ratio) & (cost < len(upper)))
    if not len(targets):
        return full, False
    j = targets[np.argmin(cost[targets])]
    pulses = []
    while j > 0:
        pulses.append(int(j - 1))
        j = back[j]
    return pulses[::-1], True


def interval(model, axis, pulses):
    lo, hi = HMIN, HMAX
    for _, q, bit in pulses:
        u, v = ray(model, q)
        gain = (axis.conjugate() * u).real
        intercept = (axis.conjugate() * v).real
        if gain <= 1e-5:
            raise Wait("gain")
        if bit:
            lo = max(lo, (intercept - EPS) / gain)
        else:
            hi = min(hi, (intercept + EPS) / gain)
    if lo > hi:
        raise Wait("inconsistent")
    return float(lo), float(hi)


def observe(k, scan, d, tol, dense, advance, detect, log):
    pulses = []
    sampled = []
    last = 0
    stop = "end"
    plan, feasible = planned(scan, d, tol, dense)
    log.update(planned=len(plan), feasible=feasible)
    for j in plan:
        tick = round(APPROACH * HZ) + STRIDE * j
        obs, a = advance(scan.commands[last:tick])
        sampled.append((obs, a))
        bit = bool(detect(scan.axis))
        pulses.append((tick, obs[-1, 1:], bit))
        last = tick
        if bit:
            stop = "hit"
            break
        if not dense and risk(HMIN, scan.threshold[j] + EPS / scan.gain[j], d) <= tol:
            stop = "silence"
            break
    log.update(
        pulses=[p[0] for p in pulses],
        stop=stop,
        scan_ticks=last,
        axis=[scan.axis.real, scan.axis.imag],
        slope=scan.margin,
        peak=scan.peak,
    )
    if not pulses:
        raise Wait("silent prior")
    return sampled, pulses
