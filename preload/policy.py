"""Use an early loading opportunity to learn which metric motion to execute."""

from types import SimpleNamespace

import numpy as np

from beam.learn import discrepancy
from catfall.motion import HZ, smooth
from cove.identify import empty, reroot
from cove.motion import survey
from cove.paths import inverse
from keystone.policy import run
from moor.infer import Law
from overlap.fit import fit
from overlap.policy import measure
from spindle.policy import Wait
from wake.contact import pathfit
from wake.drive import SPAN, delays, fields, reactions
from wake.policy import History

WINDOW = (int(4.6 * HZ) - 1, int(6.6 * HZ) - 1)


def cover(v):
    mid = complex((v.real.min() + v.real.max()) / 2, (v.imag.min() + v.imag.max()) / 2)
    return mid, float(np.max(abs(v - mid)))


def bracket(hist, est, release):
    # Find a virtual pickup pose covering every possible arrival in the
    # recorder window. Once B arrives it never leaves.
    k = est.model
    states = hist.obs[WINDOW[0] : WINDOW[1] + 1]
    end = hist.obs[release - 39 : release + 1].mean(0)
    b = 1 / (1 + est.h)
    c = b * est.c / est.b

    def at(x):
        return np.exp(1j * x[..., 0]) * (1 + x[..., 1:] @ k.law.cargo)

    if not b < c < 1:
        raise Wait("ordering")
    v = at(states)
    mid, radius = cover(v)
    yaw = states[:, 0]
    phi = (yaw.min() + yaw.max()) / 2
    home = at(end) + (1 - c) / (1 - b) * (mid - at(end))
    y = home * np.exp(-1j * phi) - 1
    k.pickup[:] = np.r_[phi, inverse(k.law.cargo) @ np.array([y.real, y.imag])]
    return float((1 - c) * abs(k.body.delta / b) * radius), float(np.ptp(yaw) / 2)


def excite(s, x, move):
    # Pulse, then synthesize damping from encoder velocity, then coast.
    u = s.copy()
    n = 4 * HZ
    stop = n + 80
    t = np.arange(80) / HZ
    u[n:stop] *= (9 * smooth((0.20 - t) / 0.10) * smooth(t / 0.05))[:, None]
    u[stop : WINDOW[1] + 1] = 0.0
    seen = [x, move(u[n:stop])]
    for j in range(stop, WINDOW[0] + 1, 4):
        v = (seen[-1][-1, 1:] - seen[-1][-4, 1:]) * HZ / 3
        u[j : j + 4] = np.clip(-0.019 * v, -0.32, 0.32)
        seen.append(move(u[j : j + 4]))
    seen.append(move(u[WINDOW[0] + 1 : WINDOW[1] + 1]))
    return u, np.vstack(seen)


def arrival(e, x, u):
    fr = fields(x, u)
    delay, scales = delays(fr, e.lin, e.z, 4 * HZ)
    idx, F, *_ = fr
    y = reactions(fr, delay, scales, e.lin, e.z)
    last = idx > WINDOW[1] + SPAN + 4
    err, tip, path, d, r, a = pathfit(e, F[last], y[last])
    return (4 * HZ - 1, tip, path, d, r, a, delay, err)


def prepare(n, read, move, exchange, log):
    s = survey(n)
    x, acc = read(s[: 4 * HZ])
    e = empty(x, acc, s[: 4 * HZ])
    sigma = np.median(abs(np.diff(x[:80], n=4, axis=0))) / (0.67449 * np.sqrt(70))
    weight = float(np.sqrt(np.clip(sigma / 1e-5, 1, 10)))
    exchange(True)
    u, x = excite(s, x, move)
    prev = None
    log["attempts"] = []
    for end in (7.5, 8.0, 9.0, 10.0):
        stop = int(end * HZ)
        x = np.vstack([x, move(u[len(x) : stop])])
        step = {"sec": end}
        log["attempts"].append(step)
        try:
            c = arrival(e, x, u[:stop])
        except Wait as ex:
            step["reason"] = str(ex)
            prev = None
            continue
        _, tip, path, d, r, a, delay, _ = c
        step.update(tip=tip)
        if prev == tip:
            break
        prev = tip
    else:
        raise Wait("unstable")
    parent, site = reroot(e.parent, tip)
    locked = e.alpha is None and (path.all() or not path.any())
    nominal = 0.025 if locked else 1 / a
    p = d * (nominal if path.any() else 1 / a) / r
    theta = r / nominal if path.any() else r * a * a * nominal
    z = e.w * np.where(path, -e.d * nominal, 1)
    if abs(p) < 0.005:
        raise Wait("offset")
    law = Law(z / p, e.lin, e.z, e.lag, None, 1.0, 0.0)
    body = SimpleNamespace(parent=parent, site=site)
    f = SimpleNamespace(
        w=e.w,
        d=e.d,
        low=nominal * (0.9 if locked else 1),
        high=nominal * (1.1 if locked else 1),
        model=SimpleNamespace(law=law, body=body),
        point=lambda x: (p, theta),
    )
    log.update(
        site=site,
        parent=parent.tolist(),
        delay=delay.tolist(),
        decision=stop,
        ambiguous=bool(locked),
    )
    return History(e, c, x, u[:stop], acc, weight), f


def act(n, goal, turn, read, move, exchange, log):
    hist, f = prepare(n, read, move, exchange, log)

    def advance(u):
        x = move(u)
        hist.cmds = np.vstack([hist.cmds, u])
        hist.obs = np.vstack([hist.obs, x])

    pulse = measure(f.model.law, 4)
    advance(np.vstack([pulse, np.zeros((4 * HZ, n))]))
    release = len(hist.obs) - 1
    log["release"] = release
    exchange(False)
    advance(pulse)

    def solve(blocks, init=None):
        est = fit(
            hist, f, WINDOW[1], release, blocks, init, sealed=True, preload=WINDOW
        )
        radius, yaw = bracket(hist, est, release)
        if not blocks:
            log.update(radius=radius, yaw=yaw)
        return est

    est = solve([])
    log["checks"] = []
    if log["yaw"] >= 0.004:
        raise Wait("rotation span")
    for sec in (2, 3, 4):
        advance(measure(f.model.law, sec))
        last = est
        est = solve([], est.par)
        gap = discrepancy(last.model, est.model, goal, turn)
        log["checks"].append([len(hist.obs), gap])
        if gap + log["radius"] < 0.00055 and log["yaw"] < 0.004:
            break
    else:
        raise Wait("uncertain")
    hist.model, hist.ratio = est.model, est.h
    log.update(
        commit=len(hist.obs),
        h=est.h,
        theta_a=est.theta_a,
        coefficients=[est.a, est.b, est.c],
    )

    def follow(u):
        hist.moves.append(u)
        return move(u)

    def revise(h, blocks):
        nonlocal est
        est = solve(blocks, est.par)
        return est.model, est.h

    return run(hist, goal, turn, follow, "chord", log, revise=revise)
