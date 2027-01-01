"""Estimate physical joint travel from cross-inertia during the transfer."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from tare.goal import ANGLE, TOL
from tare.policy import execute
from unfold.agent import ERRORS, pickup, prepare
from unfold.contest import prefer, proposals
from unfold.task import Request

from .stop import CORE, Integral

WIDTH = 101
STRIDE = 24
SPEED = 0.0002


def sample(case, index, log, ref):
    """Local cross-row regression with a time-varying acceleration coefficient."""
    ids = case.o
    i, js = ids[index], ids[index + 1 :]
    n = log.shape[-1]
    q, v = log[:-1].transpose(1, 0, 2)
    a = np.diff(log[:, 1], axis=0) * 1000.0
    y = (ref[:-1] - log[1:, 0]) * case.gain
    t = np.linspace(-1, 1, len(q))
    X = np.column_stack([np.ones_like(t), t, t**2, t**3, v, a, t[:, None] * a])
    w = np.exp(-1.5 * t**2)[:, None]
    C = np.linalg.lstsq(w * X, w * y, rcond=1e-9)[0]
    M = C[-2 * n : -n]
    center = np.mean(q, axis=0)
    delta = center.copy()
    delta[ids[: index + 1]] = 0
    base = case.B.mass[i, js] + case.B.derivative[i, js] @ delta
    b = 0.5 * (M[i, js] + M[js, i])
    power = float(base @ base)
    if power < 1e-12:
        raise ValueError("no coupling witness")
    d = float(b @ base / power)
    consistency = np.linalg.norm(b - d * base) / np.sqrt(power)
    return (
        float(center[i]),
        d,
        float(consistency),
        float(np.sqrt(max(0.0, M[i, i] / case.B.mass[i, i]))),
    )


def impact(f, q):
    """Endpoint sensitivity bounds per physical joint, allowing for downstream travel."""
    p = np.linalg.norm(f.P, axis=1)
    w = np.linalg.norm(f.W, axis=1)
    length = p * (abs(q) + 0.5 * np.maximum(abs(q) - CORE, 0.0))
    suffix = np.cumsum(length[::-1])[::-1] - length
    return np.maximum((p + w * suffix) / TOL, w / ANGLE)


def sweep(case, index, origin, goal, weight, read, ripple):
    """A monotone reference ramp plus independent low-amplitude motor excitation."""
    i = case.o[index]
    sign = np.sign(goal)
    limit = abs(goal)
    end = WIDTH + STRIDE * int(np.ceil(0.5 / SPEED / STRIDE))
    progress = np.maximum(np.arange(end) - 50, 0)
    wave = np.random.default_rng(5316 + index).normal(size=(end, len(origin)))
    ref = origin + ripple * gaussian_filter1d(wave, 1.0, axis=0)
    ref[:, i] += sign * np.minimum(progress * SPEED, 0.49)
    hist = np.empty((end, 2, len(origin)))
    start = 0
    route = Integral()
    trace = []

    for stop in range(WIDTH, end + 1, STRIDE):
        hist[start:stop] = read(ref[start:stop])
        start = stop
        x, d, e, blind = sample(
            case, index, hist[stop - WIDTH : stop], ref[stop - WIDTH : stop]
        )
        x *= sign
        route.update(x, float(np.clip(d, 0.5, 1.5)))
        pos, radius = route.finish(limit)
        trace.append([stop, x, d, e, route.y, pos, radius, route.error, weight, blind])
        if radius * weight <= 0.15:
            break
    else:
        raise ValueError("no stop")
    return sign * pos, np.array(trace), hist[stop - 1, 0].copy()


def infer(n, read, delta, turn):
    t, raw = pickup(n, read)
    if "b" not in raw:
        return t, raw, None, None
    case = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
    item = prefer(proposals(case, Request(case.approach, delta, turn)))
    return t, raw, case, item


def carry(case, item, read, ripple=0.0018):
    q = item.q.copy()
    weights = impact(item.h.f, q[case.o])
    origin = np.zeros_like(q)
    steps = {}
    last = case.last
    for index, i in enumerate(case.o[:-1]):
        if abs(q[i]) <= CORE:
            continue
        fixed, err = Integral().finish(abs(q[i]))
        if err * weights[index] <= 0.15:
            q[i] = np.sign(q[i]) * fixed
            continue
        q[i], steps[int(i)], last = sweep(
            case, index, origin, q[i], weights[index], read, ripple
        )
        origin[i] = q[i]
    return q, steps, last


def accept(item, q, steps):
    scores = [(tr[-1, 6] + tr[-1, 7]) * tr[-1, 8] for tr in steps.values()]
    return bool(
        np.max(abs(q)) <= 0.5
        and item.risk <= 2.0
        and item.physical
        and max(scores, default=0.0) <= 1.0
    )


def perform(n, read, delta, turn):
    try:
        t, _, case, item = infer(n, read, delta, turn)
        if item is None:
            return {"status": "no model"}
        q, steps, last = carry(case, item, read)
        if not accept(item, q, steps):
            return {"status": "decline"}
        execute(n, read, last, q)
        return {
            "status": "sent",
            "q": q.tolist(),
            "path": case.o.tolist(),
            "pickup": t,
            "steps": {i: len(s) for i, s in steps.items()},
        }
    except ERRORS as e:
        return {"status": "unknown", "error": str(e)}
