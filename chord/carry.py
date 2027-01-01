"""Closed-loop lift with and without virtual trials on the same prefix."""

import numpy as np

from orbital.policy import carry as previous
from orbital.policy import join, observe, profile, solve, spin, target

from .planner import differential, plan, wave


def deliver(prefix, drives, goal, act, mode="world"):
    if mode == "random":
        status, trace = previous(prefix, goal, act, "random")
        return status, trace, []
    rec, cal, u, first, fit, info = prefix
    seq = [first]
    trace = []
    ends = []
    predictions = []
    for k in range(7):
        raw = join(seq)
        if k:
            if np.linalg.norm(spin(raw[1]) - spin(raw[1][:-36])) < 0.0006:
                ends.append(len(raw[0]))
            fit, info = solve(rec, cal, raw, ends)
        if not 0.07 < fit[2] < 0.6:
            return "range", trace, predictions
        ob = observe(rec, cal, raw, fit)
        y = fit[4]
        w = ob[2] + (1 - fit[2]) * np.cross(ob[1][-1] @ spin(raw[1]), ob[3][-1])
        miss = max(np.linalg.norm(y[-1] + t * w - goal) for t in (0, 0.202))
        trace.append(
            {
                "position": y[-1],
                "miss": miss,
                "velocity": w,
                "sensitivity": info["sensitivity"],
                "theta": fit[2],
                "holder": fit[1],
            }
        )
        if k and miss < 0.00050 and info["sensitivity"] < 0.00063:
            return "stop", trace, predictions
        if k == 6:
            break
        if mode == "local":
            point = fit[3] + ob[4][-1]
            J, radius = differential(rec[0], fit, ob[0][-1], point, ob[1][-1])
            aim, _ = target(rec, raw, fit, ob, goal, 1.21)
            u = profile(u[-1], aim, 555) + wave(J, radius, 555, 0.015)
        elif mode == "world":
            try:
                (e, u, pred), (K, C, res) = plan(
                    rec, fit, ob, raw, drives, goal, u[-1], 0.015
                )
            except (ValueError, np.linalg.LinAlgError):
                return "unstable", trace, predictions
            trace[-1].update(predicted_hold=e, K=K, C=C, residual=res)
            predictions.append(pred[0][:555])
        else:
            raise ValueError(mode)
        seq.append(act(u))
    return "budget", trace, predictions
