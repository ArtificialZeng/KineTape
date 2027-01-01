"""Estimate, sweep while advancing, stop, place and pivot. Never read world position."""

from catfall.motion import HZ
from cove.paths import travel
from cove.policy import State, perform, position
from moor.policy import pivot
from sounding.policy import target
from spindle.policy import Wait

from .gate import interval, observe, risk
from .learn import update
from .plan import sweep

FRACTION = 0.42


def act(fit, goal, turn, tolerance, mode, advance, detect, move, ping, follow, log):
    k = fit.model
    if k.body.h is not None or mode in ("range", "precise"):
        state = State(k, k, k.last)
        perform(state, goal, turn, "guided", move, ping, follow, log)
        return k
    scan = sweep(k, 0j if mode == "stationary" else goal)
    seen, pulses = observe(
        k, scan, abs(goal), tolerance * FRACTION, mode == "dense", advance, detect, log
    )
    k = update(fit, seen)
    lo, hi = interval(k, scan.axis, pulses)
    h = (lo + hi) * 0.5
    error = float(risk(lo, hi, abs(goal)))
    log.update(lo=lo, hi=hi, h=h, risk=error, end_tick=round(k.seconds * HZ))
    if error > tolerance:
        raise Wait("width")
    action = target(k, goal, turn, h)
    end = (position(k) + goal / h) / k.body.delta
    y = follow(travel(k.law, k.last, end))
    log["arrival"] = y
    correction, _ = pivot(action, 0, y, follow)
    log["correct"] = correction
    y = correction[-1]["to"] if correction else y
    route, status = pivot(action, turn, y, follow)
    log.update(route=route, status=status)
    return k
