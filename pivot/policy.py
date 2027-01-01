"""Identify a hidden support, recover the hinge lines and steer the load."""

import numpy as np

from weave.identify import sweep
from weave.policy import deliver, history, join, profile

from .body import choose, empty, mounted
from .geometry import fit_lines
from .geometry import load as estimate


def probe(n):
    return sweep(78, n, size=1140, amplitude=0.063, rate=9)


def install(model, geometry, bias, play, goal):
    n = len(model[0])
    u = probe(n)
    chunks = []
    track = []
    prev = None
    begin = 0
    guided = False
    for end in [350, 505, 645, 785, 925]:
        chunks.append(play(u[begin:end]))
        begin = end
        raw = join(chunks)
        load, _candidates = estimate(model, geometry, raw, bias)
        err, theta, path, _p, _ax, strength, _b = load
        valid = 0.04 < theta < 0.65 and err < 8.0e-6 and strength > 1.0e-5
        agree = prev is not None and path == prev[2] and abs(prev[1] - theta) < 0.004
        track.append([end, theta, path, err, strength, guided])
        if valid and agree:
            break
        if valid and not guided:
            q, _, y, s = history(model, load, raw, bias)
            reg = np.column_stack((q, s))
            mapping = np.linalg.lstsq(reg, y, rcond=1.0e-5)[0]
            # Counter the current load shift while starting the requested motion.
            J = mapping[:-1].T
            desired = 0.55 * goal - mapping[-1] * np.mean(s[-20:])
            step = J.T @ np.linalg.solve(J @ J.T + 0.012**2 * np.eye(3), desired)
            step *= min(1.0, 0.09 / max(abs(step).max(), 1.0e-10))
            u[end:] += profile(np.zeros(n), step, len(u) - end)
            guided = True
        prev = load if valid else None
    if not (valid and agree):
        return None, track
    q, _R, v, slip = history(model, load, raw, bias)
    A = np.column_stack((q, slip))
    mapping = np.linalg.lstsq(A, v, rcond=1.0e-5)[0]
    J = mapping[:-1].T
    return (load, J, raw, u[end - 1]), track


def policy(n, goal, dock, play, pickup):
    pin = dock(mounted(n))
    free = play(empty(n))
    rec = choose(free)
    if rec is None:
        return "empty", None, None, None, [], []
    model, bias, _error = rec
    geometry = fit_lines(model, free, pin)
    if geometry[3] < 2 * n:
        return "rank", rec, geometry, None, [], []
    pickup()
    setup, track = install(model, geometry, bias, play, goal)
    if setup is None:
        return "withhold", rec, geometry, None, track, []
    state, trace = deliver(model, setup, goal, play, bias)
    return state, rec, geometry, setup[0], track, trace
