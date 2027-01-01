"""Discover a body and aim a single range while transporting the load."""

from dataclasses import dataclass

import numpy as np

from catfall.motion import HZ
from moor.policy import pivot
from sounding.policy import Knowledge, pose, ray, target, transition
from spindle.policy import Wait

from .bound import optimal_pose
from .identify import change_point, empty, locate
from .motion import survey
from .paths import null_wave, travel
from .refine import joint

HMIN = 1.4
HMAX = 6.5
TUBE = 0.020


@dataclass
class State:
    first: Knowledge
    updated: Knowledge
    point: np.ndarray


def position(k):
    return k.body.delta * (1 + k.law.cargo @ k.pickup[1:]) * np.exp(1j * k.pickup[0])


def optimum(c, goal, allowance):
    # Require at least half the largest progress that all possible loads can share.
    return optimal_pose(c, goal, allowance, HMAX)


def observe_body(n, goal, observe, log):
    u = survey(n, 0.023)
    obs, acc = observe(u[: 4 * HZ])
    e = empty(obs, acc, u[: len(obs)])
    log["pre_tree"] = e.parent.tolist()
    prev = None
    for sec in range(8, 14):
        y, z = observe(u[len(obs) : sec * HZ])
        obs = np.vstack((obs, y))
        acc = np.r_[acc, z]
        if prev is None:
            index, contrast, coarse = change_point(e, obs[4 * HZ :], acc[4 * HZ :])
            index += 4 * HZ
        row = {
            "event": index,
            "coarse": coarse + 4 * HZ,
            "contrast": contrast,
            "seconds": sec,
        }
        log["history"].append(row)
        if index >= len(obs) - HZ:
            row["state"] = "signal"
            continue
        try:
            law, body = locate(e, obs[index:], acc[index:])
            law, body = joint(e, law, body, obs, acc, index)
            if body.h is not None and not 1 < body.h < 8:
                raise Wait("fraction")
            k = Knowledge(law, body, obs[index], obs[-1], sec)
            if (
                prev is None
                or body.site != prev.body.site
                or np.any(body.parent != prev.body.parent)
            ):
                prev = k
                row["state"] = "confirm"
                continue
            change = abs(position(k) / position(prev) - 1) + np.linalg.norm(
                law.cargo - prev.law.cargo
            )
            row["change"] = float(change)
            prev = k
            if change > 0.09:
                raise Wait("unstable")
            row["state"] = "advance"
            break
        except Wait as exc:
            row["state"] = str(exc)
    else:
        raise Wait("identification")
    log.update(
        site=body.site,
        parent=body.parent.tolist(),
        first_fraction=None if body.h is None else 1 / (1 + body.h),
    )
    # Make task progress during the second observation rather than pausing.
    step = goal * (0.50 / body.h if body.h else 0.42 / HMAX)
    aim = (position(k) + step) / body.delta
    cmd = null_wave(law, k.last, aim, 0.12)
    y, z = observe(cmd)
    obs = np.vstack((obs, y))
    acc = np.r_[acc, z]
    law2, body2 = joint(e, law, body, obs, acc, index)
    update = Knowledge(law2, body2, k.pickup, y[-1], sec + 9)
    return State(k, update, y[-1])


def radius(u, v, reading):
    # Restrict to the public interval. Reject an unresolved two-root observation.
    if abs(u) < 1.0e-7:
        raise Wait("scale")
    a = v / u
    disc = (max(0.0, reading) / abs(u)) ** 2 - a.imag**2
    low = a.real - np.sqrt(max(0.0, disc))
    high = a.real + np.sqrt(max(0.0, disc))
    if low >= HMIN and high <= HMAX and high - low > 1.0e-6:
        raise Wait("ambiguous")
    if a.real > HMAX or (HMIN <= low <= HMAX and high > HMAX):
        high = low
    return float(np.clip(high, HMIN, HMAX))


def perform(state, goal, turn, mode, move, ping, follow, log):
    k = state.first if mode == "frozen" else state.updated
    x = state.point
    e, body = k.law, k.body
    h = body.h
    if h is None:
        if mode == "corner":
            u = transition(x[1:], pose(k), e.lag)
        else:
            d = optimum(position(k), goal, 0.0 if mode == "line" else 0.012)
            u = travel(e, x, d / body.delta, align=None if mode == "plain" else body)
        x = move(u)[-1]
        log["query"] = x.tolist()
        v, w = ray(k, x[1:])
        if abs(v) < 1.0e-7:
            raise Wait("scale")
        reading = ping()
        log.update(
            range=reading,
            radius=float(abs(v)),
            ideal_radius=float(abs(optimum(position(k), goal, 0.012))),
            slope_ratio=float((HMIN - (w / v).real) / max(abs(HMIN - w / v), 1e-12)),
            alignment=float((w / v).imag),
            projection=float((w / v).real),
        )
        h = radius(v, w, reading)
    log.update(h=float(h))
    act = target(k, goal, turn, h)
    end = (position(k) + goal / h) / body.delta
    y = follow(travel(e, x, end))
    log["arrival"] = y
    correction, _ = pivot(act, 0.0, y, follow)
    log["correct"] = correction
    y = correction[-1]["to"] if correction else y
    route, status = pivot(act, turn, y, follow)
    log.update(route=route, status=status)
