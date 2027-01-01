"""Sensor-only path selection and a final universal command check."""

import numpy as np

from screw.order import predict

from .action import LIMIT, TRACK, common, design, envelope, retain
from .slabs import Unresolved


def assess(body, cap, goal):
    plan = design(body, goal, cap)
    # Ask for stronger signals when order separation or twist precision is weak.
    ratio = max(
        np.max(envelope(body, p, plan.first, TRACK) / LIMIT) for p in plan.orders
    )
    scale = 1.0 if plan.direct else 2.0
    request = not plan.direct and (plan.gap < 1.4 or scale * ratio > 0.71)
    return plan, request, float(scale * ratio)


def preload(body, orders, up, desired):
    # Preload the PD servo for the estimated gravity torque near the endpoint.
    m = body.model
    a = m.active
    gravity = predict(m, orders, desired, up).mean(axis=0) - m.bias[a]
    cmd = desired.copy()
    cmd[a] += gravity / 14000.0
    return cmd


def command(body, orders, up, goal, initial):
    desired, bounds = common(body, orders, goal, initial)
    return desired, bounds, preload(body, orders, up, desired)


def execute(station, body, plan, goal, cap, obs):
    orders = plan.orders
    start = plan.first
    m = body.model
    history = []
    if not plan.direct:
        for _ in range(2):
            q, u = station.read(start)
            mask = retain(body, orders, q, u, plan.up, cap)
            orders = orders[mask]
            history.append(
                {"setpoint": start, "q": q, "effort": u, "kept": len(orders)}
            )
            obs["queries"] = history
            if not len(orders):
                raise Unresolved("inconsistent")
            desired, bounds, cmd = command(body, orders, plan.up, goal, start)
            if np.all(bounds <= LIMIT) or len(orders) == 1:
                break
            # Advance along the best common solution before asking again.
            start = 0.36 * q + 0.64 * desired
            start[np.setdiff1d(np.arange(len(q)), m.active)] = 0.0
    else:
        desired, bounds = start, plan.baseline
        cmd = preload(body, orders, plan.up, desired)
    obs.update(orders=orders, desired=desired, cover=bounds, cmd=cmd)
    if np.any(bounds > LIMIT) or np.max(abs(cmd)) > 0.6:
        raise Unresolved("goal")
    held = station.finish(cmd)
    delta = np.max(abs(held[:, m.active] - desired[m.active]))
    idle = np.setdiff1d(np.arange(len(cmd)), m.active)
    excursion = np.max(abs(held[:, idle]), initial=0.0)
    obs.update(tracking=delta, idle=excursion)
    return held, bool(delta <= TRACK and excursion <= 0.005)
