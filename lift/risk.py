"""Propagate all remaining load directions through a local pose approximation."""

from types import SimpleNamespace

import numpy as np

from glide.drive import DT
from glide.dynamics import regressor
from handoff.risk import linearize
from transport.bounds import Family, pack
from transport.motion import angular


def nominal(f):
    # A consistent interior second moment for differentiating the arm dynamics.
    S = f.S.copy()
    s = S[2, 2] = (f.lo + f.hi) / 2
    A = np.outer(f.b, f.b) / s
    S[:2, :2] = A + 0.5 * (f.t - np.trace(A)) * np.eye(2)
    M = f.Q.T @ S @ f.Q + np.outer(f.c, f.c)
    return f.mass * np.r_[1.0, f.c, pack(np.trace(M) * np.eye(3) - M)]


def estimate(s, path, u):
    F = Family(s.load, s.R.T @ s.axis)
    z = nominal(F)
    b = s.body
    theta = s.theta.copy()
    theta[s.Z] += s.T @ z
    q, v, a = path
    grid = np.unique(np.r_[np.arange(0, len(q), 40), 1499, 1500, 1501, len(q) - 1])
    K, D, M, _ = linearize(SimpleNamespace(body=b, theta=theta), path, grid)
    Y = regressor(b, q, v, a)
    # Linearize stiffness, damping and inverse mass only on the coarse grid.
    # Keep the exact nominal torque defects and payload rows on every tick.
    inv = np.linalg.inv(M)
    W = np.concatenate([(u - Y @ s.total)[:, :, None], -(Y[:, :, s.Z] @ s.T)], axis=-1)
    n = b.n
    block = np.concatenate([-inv @ K, -inv @ D, inv], axis=2)
    Q = np.zeros((n, 11))
    V = Q.copy()
    history = []
    for j, (start, end) in enumerate(zip(grid, np.r_[grid[1:], len(q)], strict=True)):
        B = block[j].copy()
        change = (block[j + 1] - B) / (end - start) if j + 1 < len(grid) else 0.0
        for t in range(start, end):
            V += DT * (B[:, :n] @ Q + B[:, n : 2 * n] @ V + B[:, 2 * n :] @ W[t])
            Q += DT * V
            B += change
            if t >= 1499:
                history.append(Q.copy())
    J = b.jacobian(b.forward(q[-1]))[0][s.tip]
    G = np.vstack([J, angular(b, s.tip, q[-1])]) @ np.asarray(history)
    low, high = F.intervals(G[:, :, 1:])
    box = np.maximum(abs(low + G[:, :, 0]), abs(high + G[:, :, 0]))
    pos = float(np.max(np.linalg.norm(box[:, :3], axis=1)))
    ang = float(np.rad2deg(np.max(np.linalg.norm(box[:, 3:], axis=1))))
    return {
        "position": pos,
        "angle": ang,
        "accept": bool(pos <= 0.0008 and ang <= 0.08),
    }


def screen(s, path, u):
    try:
        return estimate(s, path, u)
    except (ValueError, np.linalg.LinAlgError) as exc:
        return {"accept": False, "reason": str(exc)}
