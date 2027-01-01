"""Test an entire set of bodies against one task, including servo tracking error."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from screw.order import diff, family, linear, pose, predict, solve

from .slabs import Unresolved

LIMIT = np.array([0.003, 0.015])
TRACK = 0.00015


def envelope(body, order, q, tracking=TRACK):
    """Order-dependent position and orientation radii about the center prediction."""
    a = np.asarray(order)
    step = abs(q[a])
    w = np.linalg.norm(body.model.W[a], axis=1)
    p = np.linalg.norm(body.p[a], axis=1)
    angles = step * body.dw[a] + tracking * (w + body.dw[a])
    prefix = np.cumsum(angles) - angles
    dp = step * (body.dp[a] + p * (prefix + 0.5 * step * body.dw[a])) + tracking * (
        p + body.dp[a]
    )
    return np.array([body.dr + sum(dp), sum(angles)]) + 1.0e-9


def cost(body, order, q, goal, tracking=TRACK):
    d = diff(pose(body.model, order, q), goal)
    nominal = np.array([0.15 * np.linalg.norm(d[:3]), np.linalg.norm(d[3:])])
    return nominal + envelope(body, order, q, tracking)


def effort_radius(body, orders, q, cap):
    """Maximum error in the gravity effort predicted at measured locked positions."""
    m = body.model
    active = m.active
    idle = np.setdiff1d(np.arange(len(q)), active)
    l = np.linalg.norm(m.l, axis=1)
    w = np.linalg.norm(m.W, axis=1)
    # Idle drives cannot be ancestors of active drives. Bound their unknown
    # contributions wherever they attach, using loaded slopes and excursions.
    omitted = abs(q[idle]) @ (l[idle] + body.dl[idle])
    n = len(orders)
    full = np.zeros((n, len(q)))
    tail = np.zeros(n)
    error = np.full(n, omitted)
    angle = np.zeros(n)
    total = abs(q) @ body.dw
    for j in orders.T[::-1]:
        step = abs(q[j])
        this = step * body.dw[j]
        # Gradient = prefix including this joint times (l_j + w_j x suffix).
        grad = l[j] + w[j] * tail
        dg = body.dl[j] + body.dw[j] * tail + (w[j] + body.dw[j]) * error
        full[np.arange(n), j] = (
            cap + body.db[j] + 9.81 * (dg + (total - angle) * grad) + 1.0e-8
        )
        error += this * tail + step * (body.dl[j] + 0.5 * this * l[j])
        tail += step * l[j]
        angle += this
    return full[:, active]


def retain(body, orders, q, effort, up, cap):
    predicted = predict(body.model, orders, q, up)
    delta = abs(effort[body.model.active] - predicted)
    radius = effort_radius(body, orders, q, cap)
    return np.max(delta / radius, axis=1) <= 1.0


def common(body, orders, goal, start):
    """A proposal need not be optimal. A successful proposal must fit every order."""
    a = body.model.active
    q, _ = solve(body.model, orders[0], goal, start)

    def worst(x):
        return np.maximum.reduce([cost(body, p, x, goal) for p in orders])

    cover = worst(q)
    if np.any(cover > LIMIT) and 1 < len(orders) <= 8:

        def obj(x):
            cmd = q.copy()
            cmd[a] = x
            return np.concatenate(
                [diff(pose(body.model, p, cmd), goal) for p in orders]
            )

        q[a] = least_squares(obj, q[a], bounds=(-0.6, 0.6), max_nfev=18).x
        cover = worst(q)
    return q, cover


@dataclass
class Choice:
    orders: np.ndarray
    first: np.ndarray
    up: np.ndarray
    gap: float
    direct: bool
    ratio: float
    baseline: np.ndarray


def design(body, goal, cap):
    """Pick the first command that advances the task and separates uncertain orders."""
    m = body.model
    orders = family(m)
    if len(orders) > 720:
        raise Unresolved("size")
    a = m.active
    first = linear(m, goal)
    vertical = np.array([0.0, 0.0, 1.0])
    trial = np.maximum.reduce([cost(body, p, first, goal) for p in orders])
    if np.all(trial <= LIMIT):
        return Choice(
            orders, first, vertical, 0.0, True, float(max(trial / LIMIT)), trial
        )
    cmd, cover = common(body, orders, goal, first)
    ratio = float(np.max(cover / LIMIT))
    if ratio <= 1.0:
        return Choice(orders, cmd, vertical, 0.0, True, ratio, cover)
    if len(orders) == 1:
        raise Unresolved("precision")
    initial = np.linalg.norm(diff((m.lever, np.eye(3)), goal))
    # A short linear look-ahead is independent of connectivity.
    if np.max(envelope(body, orders[0], first) / LIMIT) > 1.8:
        raise Unresolved("precision")
    rng = np.random.default_rng(13)
    best = None
    for i in range(24):
        q = 0.5 * first
        up = vertical.copy()
        if i:
            q[a] = np.clip(q[a] + rng.uniform(-0.065, 0.065, len(a)), -0.26, 0.26)
            up[:2] = rng.uniform(-1.0, 1.0, 2)
            up /= np.linalg.norm(up)
        f = predict(m, orders, q, up)
        rad = effort_radius(body, orders, q, cap)
        u, v = np.triu_indices(len(orders), 1)
        gap = np.min(np.max(abs(f[u] - f[v]) / (rad[u] + rad[v]), axis=1))
        if best is not None and gap <= best.gap:
            continue
        # A candidate must improve on the closest possible initial distance.
        if all(
            np.linalg.norm(cost(body, p, q, goal, tracking=0.002) / [0.15, 1.0])
            < 0.995 * (initial - body.dr / 0.15)
            for p in orders
        ):
            best = Choice(orders, q, up, float(gap), False, ratio, cover)
    if best is None:
        raise Unresolved("progress")
    return best
