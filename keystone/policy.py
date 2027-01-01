"""One stream per attempt. Only heading and encoders after the gate closes."""

from dataclasses import dataclass

import numpy as np

from beam.gate import interval, observe, risk
from beam.learn import integral, update
from beam.plan import sweep
from beam.policy import FRACTION
from catfall.motion import HZ
from cove.paths import travel
from cove.policy import position
from cove.refine import joint
from moor.plan import steer_path, xy
from moor.policy import ROUNDS, pivot
from sounding.policy import Knowledge, target
from spindle.policy import Wait

from .chord import REST, tail


@dataclass
class History:
    fit: object
    obs: np.ndarray
    acc: np.ndarray
    axis: complex
    pulses: list
    model: Knowledge
    ratio: float


def commit(fit, goal, advance, detect, log):
    k = fit.model
    if k.body.h is not None:
        log["h"] = float(k.body.h)
        return History(fit, fit.obs, fit.acc, 0j, [], k, k.body.h)
    scan = sweep(k, goal)
    seen, pulses = observe(
        k, scan, abs(goal), 0.001 * FRACTION, False, advance, detect, log
    )
    k = update(fit, seen)
    lo, hi = interval(k, scan.axis, pulses)
    h = (lo + hi) / 2
    error = float(risk(lo, hi, abs(goal)))
    log.update(lo=lo, hi=hi, h=h, risk=error)
    if error > 0.001:
        raise Wait("width")
    return History(
        fit,
        np.vstack([fit.obs] + [p[0] for p in seen]),
        np.concatenate([fit.acc] + [p[1] for p in seen]),
        scan.axis,
        pulses,
        k,
        h,
    )


def refit(hist, blocks):
    f = hist.fit
    k = f.model
    obs = np.vstack([hist.obs] + blocks)
    law, body = joint(
        f.root,
        k.law,
        k.body,
        obs,
        hist.acc,
        f.idx,
        angular=lambda x: integral(x) / f.weight,
        sensor_end=len(hist.obs),
    )
    updated = Knowledge(law, body, k.pickup, obs[-1], len(obs) / HZ)
    h = body.h
    if hist.pulses:
        h = sum(interval(updated, hist.axis, hist.pulses)) / 2
    if h is None or not 1 < h < 8:
        raise Wait("ratio")
    return updated, h


def error(k, h, q, yaw, goal):
    z = np.exp(1j * yaw) * k.body.delta * (1 + k.law.cargo @ q)
    return h * (z - position(k)) - goal


def run(hist, goal, turn, move, mode, log, *, revise=refit, decide=None):
    k, h = hist.model, hist.ratio
    action = target(k, goal, turn, h)
    approach = travel(k.law, k.last, (position(k) + goal / h) / k.body.delta)
    if mode == "beam":

        def follow(cmd, feedback=None):
            return float(move(cmd)[-1, 0])

        yaw = follow(approach)
        first, _ = pivot(action, 0, yaw, follow)
        second, status = pivot(action, turn, first[-1]["to"] if first else yaw, follow)
        log.update(arrival=yaw, correct=len(first), route=len(second), status=status)
        return k, h

    blocks = []
    shots = []
    log["shots"] = shots

    def settle(cmd, phase, stage):
        nonlocal k, h, action
        blocks.append(move(cmd[:-REST]))
        q = cmd[-1]
        yaw = blocks[-1][-25:, 0].mean()
        gap = action.heading + phase - yaw
        item = {"tick": sum(map(len, blocks)), "stage": stage, "gap": float(gap)}
        if mode != "frozen":
            try:
                updated, ratio = revise(hist, blocks)
                action = target(updated, goal, turn, ratio)
                k, h = updated, ratio
            except Wait as ex:
                item["fallback"] = str(ex)
        miss = error(k, h, q, yaw, goal)
        prior = error(hist.model, hist.ratio, q, yaw, goal)
        planned = (
            miss if decide is None else decide(prior, miss, gap, item, k, h, q, yaw)
        )
        residual = -planned / (np.exp(1j * yaw) * k.body.delta * h)
        u, kind = tail(k.law, q, residual, gap, mode)
        blocks.append(move(u))
        item.update(
            kind=kind, prior=xy(prior).tolist(), estimate=xy(miss).tolist(), h=float(h)
        )
        shots.append(item)
        return u[-1], float(blocks[-1][-1, 0])

    q, yaw = settle(approach, 0, "travel")
    for stage, phase in [("correct", 0), ("route", turn)]:
        count = 0
        status = "budget"
        for _ in range(ROUNDS):
            gap = action.heading + phase - yaw
            if abs(gap) < 0.002:
                status = "done"
                break
            # Continue at the last reference, including its null-space offset.
            V = action.V
            w = 1 + k.law.cargo @ q
            origin = q - V @ xy(w - 1)
            try:
                cmd, _, _ = steer_path(
                    k.law,
                    q,
                    np.maximum(0.01, action.room - abs(origin)),
                    gap,
                    V,
                    w,
                    origin=origin,
                )
            except Wait as ex:
                status = str(ex)
                break
            q, yaw = settle(cmd, phase, stage)
            count += 1
        log[stage] = count
        log[stage + "_status"] = (
            status if abs(action.heading + phase - yaw) >= 0.002 else "done"
        )
    return k, h
