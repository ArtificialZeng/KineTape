"""Predict unseen action consequences from the identified moments."""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import lsq_linear

from orbital.policy import spin
from pivot.geometry import motion
from weave.identify import matvec
from weave.policy import profile

from .drive import derivative, fit_drives
from .metric import inertia
from .world import build, predict


def empty_model(rec, cal, raw, command):
    X = cal[0]
    z = np.r_[np.linalg.lstsq(X[:, :-1], -X[:, -1], rcond=1e-5)[0], 1.0, np.zeros(9)]
    drives = fit_drives(rec[0], z, raw, command)
    return z, drives


def compliance(Q, s, y):
    """Infer the restoring and damping tensors from changes in acceleration."""

    def smooth(x):
        return gaussian_filter1d(x, 4, axis=0)[25:-25]

    u = smooth(s)
    v = smooth(derivative(s))
    acc = smooth(matvec(Q.transpose(0, 2, 1), derivative(derivative(y))))

    def diff(x):
        return (x[25:] - x[:-25])[::3]

    X = diff(np.column_stack([u, v]))
    Y = -diff(acc)
    wt = np.ones(len(X))
    for _ in range(6):
        A = np.linalg.lstsq(wt[:, None] * X, wt[:, None] * Y, rcond=1.0e-6)[0]
        err = np.linalg.norm(Y - X @ A, axis=1)
        wt = 1 / np.sqrt(np.maximum(0.002, err))

    def positive(M):
        e, R = np.linalg.eigh((M + M.T) * 0.5)
        return (R * np.maximum(e, 1.0e-4)) @ R.T

    return positive(A[:3]), positive(A[3:]), np.median(err)


def anchor(model, fit, ob, drives):
    q, R, _V, _B, s, _o = ob
    _, holder, theta, p, y, z = fit
    Q = motion(model, q, R)[0][:, holder]
    K, C, err = compliance(Q, s, y)
    ratio = theta / (1 - theta)
    eq = p + s[-1]
    world = build(model, z, drives, (holder, eq, K * ratio, C * ratio))
    return world, eq, K, C, err


def differential(model, fit, qs, point, R):
    _, holder, theta, _p, _y, z = fit
    M, B, J = inertia(model, z, qs[None], (holder, point, np.zeros((1, 3))))
    G = M[0, :3]
    turn = -np.linalg.solve(G[:, :3], G[:, 3:-3])
    jac = (1 - theta) * R @ (J[0, :, 3:-3] + J[0, :, :3] @ turn)
    return jac, R @ B[0]


def imagine(model, fit, ob, raw, world, point, u):
    q, R, V, B, _s, o = ob
    _, holder, theta, _p, y, _z = fit
    qs, S, _rates = predict(
        world, u, q0=np.r_[q[-1], np.zeros(3)], omega=spin(raw[1]), act=q[-1]
    )
    A = R[-1] @ S
    Q, ell, _ = motion(model, qs[:, :-3], A)
    pos = matvec(Q[:, holder], point + qs[:, -3:]) - matvec(Q, ell).sum(1)
    a = holder
    while a != -1:
        pos += (Q[:, model[0][a]] - Q[:, a]) @ o[a]
        a = model[0][a]
    yhat = (
        y[-1] + 0.002 * np.arange(len(pos))[:, None] * V + (1 - theta) * (pos - B[-1])
    )
    return yhat, qs[:, :-3], A, qs[:, -3:]


def step(J, r, low, high):
    n = len(low)
    return lsq_linear(
        np.vstack([J, 0.003 * np.eye(n)]), np.r_[r, np.zeros(n)], bounds=(low, high)
    ).x


def wave(J, B, leg, amplitude):
    r = J.T @ B
    P = np.eye(len(r)) - np.outer(r, r) / max(1.0e-15, r @ r)
    _, s, V = np.linalg.svd(J @ P, full_matrices=False)
    v = V[0] * np.sign(V[0, abs(V[0]).argmax()])
    t = np.minimum(1.0, np.arange(leg) / 245.0)
    b = np.sin(3 * np.pi * t) ** 2 - np.sin(2 * np.pi * t) ** 2
    return np.outer(b, v) * min(0.11, amplitude / max(s[0], 1.0e-6))


def plan(rec, fit, ob, raw, drives, goal, last, amp=0.011):
    model = rec[0]
    world, point, K, C, err = anchor(model, fit, ob, drives)
    q, R, V, _B, _s, _o = ob
    y = fit[4]
    leg = 555
    J, r = differential(model, fit, q[-1], point, R[-1])
    low = np.maximum(-0.73, last - 0.28)
    high = np.minimum(0.73, last + 0.28)
    target = last + step(J, goal - y[-1] - V * 1.21, low - last, high - last)
    pulse = wave(J, r, leg, amp)
    choices = []
    for _ in range(3):
        u = profile(last, target, leg) + pulse
        pred = imagine(
            model, fit, ob, raw, world, point, np.vstack([u, np.tile(target, (100, 1))])
        )
        path, positions, T, slip = pred
        miss = np.linalg.norm(goal - path[leg:], axis=1).max()
        choices.append((miss, u, pred))
        if miss < 0.000075:
            break
        J, r = differential(model, fit, positions[-51], point + slip[-51], T[-51])
        target += step(J, goal - path[-51], low - target, high - target)
        target = np.clip(target, low, high)
    return min(choices, key=lambda item: item[0]), (K, C, err)
