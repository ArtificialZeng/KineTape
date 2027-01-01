"""Solve simultaneously for the endpoint and the motion accumulated under extra load."""

from dataclasses import replace

import numpy as np

from catfall.motion import HZ
from cove.paths import travel
from keystone.policy import run
from overlap.fit import fit
from overlap.policy import measure, prepare
from sounding.policy import Knowledge
from spindle.policy import Wait


def cancel(f, s, ratio, goal):
    # Displacement = f * (V_end - V_capture) - (ratio-1) * s * sum(delta V_loaded).
    M = np.column_stack((f, (1 - ratio) * s))
    if np.linalg.cond(M) > 1e5:
        raise Wait("dependent gains")
    end, loaded = np.linalg.solve(M, np.full(2, goal))
    stretch = max(abs((f - (ratio - 1) * s) * loaded / goal))
    return end, loaded, float(stretch)


def steps(stretch, limit=10):
    p = 0.0
    for _ in range(limit):
        p = min(1.0, p + (0.66 + p) / max(stretch, 1e-8))
        yield p
        if p == 1.0:
            return
    raise Wait("exchange budget")


def act(n, goal, turn, read, move, toggle, log, *, adapt=False):
    hist, f = prepare(n, read, move, log)
    if not log["need"]:
        raise Wait("not a scalar ambiguity")
    capture = hist.obs[hist.contact[0]]

    def feature(law, x):
        return np.exp(1j * x[0]) * (1 + law.cargo @ x[1:])

    def sample(cmd):
        hist.cmds = np.vstack((hist.cmds, cmd))
        x = move(cmd)
        hist.obs = np.vstack((hist.obs, x))
        return np.mean(x[-60:], axis=0)

    def glide(law, last, target):
        u = travel(law, last, target, duration=2.25)
        return np.vstack((u, np.tile(u[-1], (4 * HZ, 1))))

    # Learn the two reaction laws without trying to recover a unique mass.
    first = f.model.law
    pulse = measure(first, seconds=7) * 0.82

    def probe(law):
        x = sample(pulse)
        return sample(glide(law, x, feature(law, capture)))

    before = probe(first)
    at = len(hist.obs) - 1
    toggle(True)
    last = probe(first)
    (base, full), a, c, p = fit(hist, f, at, at, same_point=True)
    ratio = c / a
    if not 1.1 < ratio < (7.4 if adapt else 4):
        raise Wait("ratio")
    theta = np.array([1.0 / 7.5, 1.0 / 2.4])
    if adapt:
        theta[1] = min(theta[1], 0.999 / ratio)
    radii = p * np.where(hist.contact[2].all(), a / theta, np.ones(2))
    end, loaded, stretch = cancel((1 - theta) * radii, theta * radii, ratio, goal)
    V = lambda x: feature(base, x)
    origin = V(capture)
    carrier = 0j
    log.update(
        ratio=float(ratio),
        stretch=stretch,
        end=[float(end.real), float(end.imag)],
        loaded=[float(loaded.real), float(loaded.imag)],
        switch=at,
        planned=len(hist.obs),
        pulses=[],
    )

    def go(law, x, target):
        return np.mean(move(glide(law, x, target))[-60:], axis=0)

    for progress in steps(stretch, 64 if adapt else 10):
        stop = go(full, last, V(before) + progress * loaded - carrier)
        carrier += V(stop) - V(before)
        toggle(False)
        log["pulses"].append(
            [float(progress), float(carrier.real), float(carrier.imag)]
        )
        if progress >= 1:
            last = stop
            break
        before = last = go(base, stop, origin + progress * end)
        toggle(True)

    # This representative only normalizes the old steering API. Its gain cancels.
    h = 1 / a - 1
    body = replace(f.model.body, delta=p * a, h=h)
    hist.model = Knowledge(base, body, capture, last, 0.0)
    hist.ratio = h
    log["sum_error"] = float(abs(carrier - loaded))

    def fixed(his, blocks):
        return his.model, his.ratio

    return run(hist, (1 - a) * p * end, turn, move, "chord", log, revise=fixed)
