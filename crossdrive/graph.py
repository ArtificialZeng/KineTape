"""Physical-coordinate integration with an unknown ratio at every port."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from odometer.policy import impact
from odometer.stop import CORE, Integral

WIDTH = 101
STRIDE = 24


def readout(case, obs, ref):
    order = case.o
    n = obs.shape[-1]
    p, v = obs[:-1].transpose(1, 0, 2)
    a = np.diff(obs[:, 1], axis=0) * 1000.0
    y = (ref[:-1] - obs[1:, 0]) * case.gain
    t = np.linspace(-1.0, 1.0, len(p))
    X = np.column_stack([np.ones_like(t), t, t**2, t**3, v, a, t[:, None] * a])
    w = np.exp(-1.5 * t**2)[:, None]
    C = np.linalg.lstsq(w * X, w * y, rcond=1e-9)[0]
    M = C[-2 * n : -n]
    center = np.mean(p, axis=0)
    side = center.copy()
    side[order] = 0.0
    correction = case.B.derivative @ side
    ix = np.ix_(order, order)
    return center[order], (0.5 * (M + M.T) - correction)[ix]


def rigid(case, item, q, mode):
    o = case.o
    M = case.B.mass[np.ix_(o, o)].copy()
    if mode == "home":
        return M
    if mode == "linear":
        return M + case.B.derivative[np.ix_(o, o, o)] @ q
    h = item.h
    upper = h.model.field(h.f, q) @ h.C
    i, j = h.model.tri
    M[i, j] += upper
    M[j, i] = M[i, j]
    return M


def scale(M, H, x, single=False):
    n = len(x)
    i, j = np.triu_indices(n, 1)
    f, g = M[i, j], H[i, j]
    w = np.minimum(abs(f), abs(g)) / np.sqrt(M.diagonal()[i] * M.diagonal()[j])
    valid = (f * g > 0) & (w > 0.001)
    incidence = np.eye(n)[i] + np.eye(n)[j]
    active = np.flatnonzero(abs(x) > CORE)
    out = np.ones(n)
    if len(active) == 0:
        return out, 1.0, 0.0
    if single:
        for k in active:
            take = valid & ((i == k) | (j == k))
            if not take.any():
                raise ValueError("isolated drive")
            out[k] = np.clip(
                np.average(g[take] / f[take], weights=w[take] ** 2), 0.5, 1.5
            )
        return out, 0.0, 0.0
    W = w[valid]
    A = incidence[valid][:, active] * W[:, None]
    b = np.log(g[valid] / f[valid]) * W
    l, _, rank, sv = np.linalg.lstsq(A, b, rcond=1e-7)
    out[active] = np.exp(np.clip(l, np.log(0.5), np.log(1.5)))
    return (
        out,
        (float(sv[-1]) if rank == len(active) else 0.0),
        float(np.linalg.norm(A @ l - b)),
    )


def integrate(case, item, x, H, routes, mode):
    sign = np.sign(x)
    z = np.array([a.y for a in routes])
    old = np.array([a.x for a in routes])
    speed = np.array([a.d for a in routes])
    q = np.where(abs(x) <= CORE, x, sign * (z + (abs(x) - old) * speed))
    M = rigid(case, item, q, mode)
    ratio, sv, error = scale(M, H, x, single=mode == "single")
    if mode == "diagonal":
        ratio = np.clip(np.sqrt(np.maximum(H.diagonal() / M.diagonal(), 0.0)), 0.5, 1.5)
    for a, r, p in zip(routes, ratio, x, strict=True):
        a.update(abs(p), r)
    return ratio, sv, error


def carry(case, item, read, mode="finite", rate=0.00020, ripple=0.0018):
    o = case.o
    q = item.q.copy()
    goal = abs(q[o])
    signs = np.sign(q[o])
    weights = impact(item.h.f, q[o])
    routes = [Integral() for _ in o]
    stop = np.zeros(len(o), int) - 1
    start = 0
    T = WIDTH + STRIDE * int(
        np.ceil(max(0.56, 2 * min(goal.max(), 0.5) + 0.03) / rate / STRIDE)
    )
    clock = np.maximum(np.arange(T) - 50, 0)
    vel = rate * np.clip(goal / max(0.06, goal.max()), 0.4, 1.0)
    ramp = np.minimum(clock[:, None] * vel, 0.49) * signs
    ref = np.zeros((T, len(q)))
    noise = (
        gaussian_filter1d(
            np.random.default_rng(9224).normal(size=ref.shape), 1.0, axis=0
        )
        * ripple
    )
    obs = np.empty((T, 2, len(q)))
    rows = []
    for end in range(WIDTH, T + 1, STRIDE):
        sub = slice(start, end)
        ref[sub, o] = ramp[sub]
        ref[sub] += noise[sub]
        obs[sub] = read(ref[sub])
        start = end
        t = slice(end - WIDTH, end)
        x, H = readout(case, obs[t], ref[t])
        d, sv, err = integrate(case, item, x, H, routes, mode)
        tail = np.zeros(len(o))
        for k, i in enumerate(o):
            if stop[k] >= 0:
                continue
            if goal[k] <= CORE:
                pos = goal[k]
            else:
                pos, tail[k] = routes[k].finish(goal[k])
            q[i] = pos * signs[k]
            if tail[k] * weights[k] <= 0.15:
                stop[k] = end
                ramp[end:, k] = q[i]
        rows.append(
            (
                end,
                x,
                H,
                d,
                sv,
                err,
                tail,
                q[o].copy(),
                np.where(
                    abs(x) <= CORE, x, np.sign(x) * np.array([a.y for a in routes])
                ),
                np.array([a.error for a in routes]),
            )
        )
        if np.all(stop >= 0):
            break
    else:
        raise ValueError("window exhausted")
    return (
        q,
        stop,
        obs[end - 1, 0].copy(),
        {
            key: np.array(values)
            for key, values in zip(
                ("ticks", "x", "H", "d", "sv", "res", "tail", "plan", "s", "err"),
                zip(*rows, strict=True),
                strict=True,
            )
        },
    )


def alternative(case, item, data, stop, mode):
    """Use the active windows and stopping times but change only the ratio estimator."""
    o = case.o
    q = item.q.copy()
    routes = [Integral() for _ in o]
    for t, x, H in zip(data["ticks"], data["x"], data["H"], strict=True):
        integrate(case, item, x, H, routes, mode)
        for k in np.flatnonzero(stop == t):
            g = abs(item.q[o[k]])
            if g <= CORE:
                continue
            a = routes[k]
            pos = a.finish(g)[0] if a.y <= g else a.x + (g - a.y) / a.d
            q[o[k]] = np.sign(q[o[k]]) * pos
    return q
