"""One history, via commands and noisy encoder replies only."""

import numpy as np
from scipy.optimize import least_squares

from odometer.policy import impact, infer
from tare.goal import ANGLE, TOL
from tare.policy import execute
from unfold.agent import ERRORS
from unfold.fit import uncertainty
from unfold.task import Request, residual

from .graph import carry


def plan(case, item, delta, turn):
    """Search for a shorter feasible solution inside the worst-ratio motor budget."""
    task = Request(case.approach, delta, turn)
    o = case.o
    if len(o) == 6 and max(abs(item.q)) <= 0.25:
        return item
    q = item.q.copy()

    def cost(x):
        q[o] = x
        r = residual(item.h.f, q, task)
        return np.r_[r[:3] / TOL, r[3:] / ANGLE, x * 0.12]

    seeds = (item.q[o], np.zeros(len(o)))
    fits = [
        least_squares(cost, np.clip(x, -0.25, 0.25), bounds=(-0.25, 0.25), max_nfev=60)
        for x in seeds
    ]
    f = min(fits, key=lambda v: v.cost)
    q[o] = f.x
    if np.linalg.norm(f.fun[: -len(o)]) < 0.04 and (
        max(abs(item.q)) > 0.25 or np.linalg.norm(q) < np.linalg.norm(item.q)
    ):
        p, a = uncertainty(item.h, lambda t: residual(t, q, task))
        item.q = q
        item.risk = float(max(p / TOL, a / ANGLE))
    return item


def accept(item, q, stop, data):
    rows = np.searchsorted(data["ticks"], stop)
    radii = (data["tail"] + data["err"])[rows, np.arange(len(stop))]
    weights = impact(item.h.f, item.q[item.h.f.order])
    return bool(
        np.max(abs(q)) <= 0.5
        and item.risk <= 2.0
        and item.physical
        and np.min(data["sv"]) >= 0.001
        and max(radii * weights) <= 1.0
    )


def perform(n, read, delta, turn):
    try:
        t, _, case, item = infer(n, read, delta, turn)
        if item is None:
            return {"status": "no model"}
        item = plan(case, item, delta, turn)
        q, stop, last, data = carry(case, item, read)
        if not accept(item, q, stop, data):
            return {"status": "decline"}
        execute(n, read, last, q)
        return {
            "status": "sent",
            "q": q.tolist(),
            "path": case.o.tolist(),
            "pickup": t,
            "stops": stop.tolist(),
        }
    except ERRORS as e:
        return {"status": "unknown", "error": str(e)}
