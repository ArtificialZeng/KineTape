"""Inputs are a relative pose goal, known base kinematics and observed efforts."""

from dataclasses import dataclass

import numpy as np

from .infer import certainty, estimate
from .order import design, diff, family, linear, pose, predict, solve


@dataclass
class Plan:
    model: object
    orders: np.ndarray
    first: np.ndarray
    gap: float
    query: np.ndarray
    up: np.ndarray
    reason: str


def observe(X0, y0, X, stream):
    if np.linalg.matrix_rank(X0) < 13:
        return None, None, None, []
    b = np.linalg.lstsq(X0, y0, rcond=None)[0]
    log = []
    n = 0
    rows = []
    for j in (121, 151, 181, 211, 241, 271, 361):
        rows.extend(next(stream) for _ in range(j - n))
        n = j
        z = np.stack(rows)
        delta = z - X[:n] @ b
        scale = (
            certainty(X0, X[:n], delta)
            if np.linalg.matrix_rank(delta[:, :6]) == 6
            else 100.0
        )
        log.append([j, scale])
        if scale <= 0.0015:
            break
    if log[-1][1] > 0.006:
        return None, b, z, log
    return estimate(b, X[:n], z), b, z, log


def motion_plan(model, goal):
    orders = family(model)
    start = linear(model, goal)
    plan = Plan(
        model, orders, start, 0.0, np.zeros_like(start), np.array([0.0, 0.0, 1.0]), ""
    )
    if not len(model.active) or np.any(model.kind == 0):
        plan.reason = "signal"
    elif len(orders) > 1:
        proposal = design(model, orders, goal, start)
        if proposal is None:
            plan.reason = "progress"
        else:
            plan.gap, plan.query, plan.up = proposal
    return plan


def compare(plan, q, reading):
    m = plan.model
    u = predict(m, plan.orders, q, plan.up)
    error = np.linalg.norm(u - reading[m.active], axis=1)
    best = error.argmin()
    return best, error


def decide(plan, goal, best, error):
    """Accept ambiguity only when the same command fits all retained orders."""
    m = plan.model
    if error[best] > 0.018:
        return None, "effort"
    cmd, _ = solve(m, plan.orders[best], goal, plan.first)
    for seq in plan.orders[error <= error[best] + 0.009]:
        d = diff(pose(m, seq, cmd), goal)
        if np.linalg.norm(d[:3]) * 0.15 > 0.0018 or np.linalg.norm(d[3:]) > 0.01:
            return None, "ambiguity" if not np.array_equal(
                seq, plan.orders[best]
            ) else "fit"
    return cmd, "go"
