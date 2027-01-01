"""First flight with a freely translating unseen load."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from pivot.body import choose, empty
from pivot.geometry import motion
from skate.policy import spin, stimulus
from weave.identify import matvec, record, sweep
from weave.policy import join, profile

from .inverse import prep, solve


def observe(rec, cal, raw, fit):
    _, j, theta, p, y, z = fit
    model, bias, _ = rec
    P, c, _, _ = model
    vb, omega = cal[1:]
    V = vb + np.cross(omega, c + theta * (p - c))
    t = 0.002 * np.arange(len(y))
    q, R, _ = record(raw, bias)
    Q, ell, _ = motion(model, q, R)
    B = p - c + (y - t[:, None] * V) / (1 - theta)
    D = matvec(Q, ell).sum(1)
    o = z[6 * (len(P) + 1) : -10].reshape(-1, 3) / theta
    a = j
    L = np.zeros_like(y)
    while a != -1:
        L += (Q[:, P[a]] - Q[:, a]) @ o[a]
        a = P[a]
    s = matvec(Q[:, j].transpose(0, 2, 1), B + D - L) - p
    return q, R, V, B, s, o


def target(rec, raw, fit, ob, goal, duration):
    model = rec[0]
    _, j, theta, p, y, _z = fit
    P, _c, _, _ = model
    q, R, V, B, s, o = ob
    n = len(P)
    d = 8
    # Fit a local turn model including translations at the hidden holder.
    X = np.column_stack((q, s))
    dx = X[d:] - X[:-d]
    Z = Rotation.from_matrix(R[:-d].transpose(0, 2, 1) @ R[d:]).as_rotvec()
    weight = 1 / (0.035 + np.sum((q[d:] - q[-1]) ** 2, axis=1))
    W = np.linalg.lstsq(
        np.column_stack((dx, np.ones(len(dx)))) * weight[:, None],
        Z * weight[:, None],
        rcond=1.0e-6,
    )[0]
    omega = spin(raw[1])

    def predict(qs):
        T = (
            R[-1]
            @ Rotation.from_rotvec((qs - q[-1]) @ W[:n] + omega * duration).as_matrix()
        )
        Q, ell, _ = motion(model, qs, T)
        D = matvec(Q, ell).sum(1)
        a = j
        L = np.zeros_like(D)
        while a != -1:
            L += (Q[:, P[a]] - Q[:, a]) @ o[a]
            a = P[a]
        future = L + Q[:, j] @ (p + s[-1]) - D
        return y[-1] + duration * V + (1 - theta) * (future - B[-1])

    step = q[-1].copy()
    dq = 1.0e-4 * np.eye(n)
    low = np.maximum(-0.73, step - 0.27)
    high = np.minimum(0.73, step + 0.27)
    for _ in range(3):
        J = (predict(step + dq) - predict(step - dq)).T / 0.0002
        miss = goal - predict(step[None])[0]
        reg = np.vstack((J, np.eye(n) * 0.005))
        update = lsq_linear(
            reg, np.r_[miss, np.zeros(n)], bounds=(low - step, high - step)
        ).x
        step = np.clip(step + update, low, high)
    return step, J


def pulse(J, k, leg, arm):
    """Two orthogonal port directions with orthogonal temporal derivatives."""
    if arm == "direct":
        return np.zeros((leg, J.shape[1]))
    if arm == "aimed":
        directions = np.linalg.svd(J, full_matrices=False)[2][:2]
        # Fix the sign convention for deterministic playback.
        directions *= np.sign(
            directions[np.arange(2), np.abs(directions).argmax(axis=1)]
        )[:, None]
    elif arm == "random":
        directions = np.linalg.qr(
            np.random.default_rng(311 + k).normal(size=(J.shape[1], 2))
        )[0].T
    else:
        raise ValueError(arm)
    t = np.minimum(1.0, np.arange(leg) / 250.0)
    b = np.column_stack((np.sin(2 * np.pi * t) ** 2, np.sin(3 * np.pi * t) ** 2))
    return 0.078 * (b @ directions)


def start(n, act, guide, attach):
    f = act(empty(n))
    rec = choose(f)
    if rec is None:
        return None
    g = guide(1.32 * stimulus(f))
    cal = prep(rec, f, g)
    attach()
    u = sweep(192, n, size=539, amplitude=0.23, rate=6.2)[:700]
    raw = act(u)
    fit, info = solve(rec, cal, raw)
    return rec, cal, u, raw, fit, info


def decide(y, w, goal, info, quiet):
    miss = max(np.linalg.norm(y[-1] + t * w - goal) for t in (0, 0.202))
    plain = bool(miss < 0.00075)
    guarded = bool(
        plain
        and quiet
        and info["ratio"] > 1.40
        and miss + 0.65 * info["sensitivity"] < 0.00095
    )
    return miss, plain, guarded


def carry(prefix, goal, act, arm="aimed", audit=None):
    rec, cal, u, first, fit, info = prefix
    leg = 555
    seq = [first]
    trace = []
    ends = []
    for k in range(7):
        raw = join(seq)
        quiet = False
        if k:
            quiet = bool(np.linalg.norm(spin(raw[1]) - spin(raw[1][:-36])) < 0.0006)
            if quiet:
                ends.append(len(raw[0]))
            fit, info = solve(rec, cal, raw, ends)
        if not (0.07 < fit[2] < 0.6):
            return "range", trace
        ob = observe(rec, cal, raw, fit)
        y = fit[4]
        w = ob[2] + (1 - fit[2]) * np.cross(ob[1][-1] @ spin(raw[1]), ob[3][-1])
        miss, plain, guarded = decide(y, w, goal, info, quiet)
        row = {
            "tick": len(y),
            "theta": fit[2],
            "holder": fit[1],
            "position": y[-1],
            "velocity": w,
            "slide": ob[4][-1],
            "miss": miss,
            "sensitivity": info["sensitivity"],
            "ratio": info["ratio"],
            "quiet": quiet,
            "plain": plain,
            "stop": guarded,
        }
        trace.append(row)
        if audit is not None:
            audit(k, row, y, ob[4])
        if guarded:
            return "stop", trace
        if k == 6:
            break
        aim, J = target(rec, raw, fit, ob, goal, leg * 0.002 + 0.1)
        u = profile(u[-1], aim, leg) + pulse(J, k, leg, arm)
        seq.append(act(u))
    return "budget", trace
