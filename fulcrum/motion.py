"""Tilt the carrier while leaving every candidate rotor reference unchanged."""

import numpy as np
from scipy.optimize import least_squares

from glide.drive import DT, LIMIT
from glide.dynamics import regressor
from tray.policy import Motion, geometry, vertical


def pose(body, q, goal, up):
    q = q.copy()
    for _ in range(36):
        p, R, J, W = geometry(body, body.n, q)
        h = R[2, :]
        residual = np.r_[p - goal, 0.25 * (h[:2] - up)]
        if np.linalg.norm(residual) < 5.0e-7 and h[2] > 0:
            return q
        dh = (np.cross(np.array([0.0, 0.0, 1.0]), W.T) @ R).T
        A = np.vstack([J, 0.25 * dh[:2]])
        dq = A.T @ np.linalg.solve(A @ A.T + 2.0e-6 * np.eye(5), residual)
        q -= dq * min(1.0, 0.15 / max(1.0e-10, max(abs(dq))))
    raise ValueError("carrier IK failed")


def leg(s, law, first, goal, up, duration, total, command=None):
    """Rest to rest. PD is live at every tick, including the reading window."""
    a = s.b
    body = law.body
    n = round(duration / DT)
    steps = round(total / DT)
    prev = s.q[-1]
    end = endpoint(body, prev, goal, up)
    t = np.minimum(np.arange(steps + 1) / n, 1.0)[:, None]
    phase = t**3 * (10 + t * (-15 + 6 * t))
    q = prev + (end - prev) * phase
    v = np.vstack([np.zeros(a.n), np.diff(q, axis=0) / DT])
    Y = regressor(body, q[:-1], v[:-1], np.diff(v, axis=0) / DT)

    def load(z):
        _, R, J, W = geometry(body, body.n, z)
        return first.mass * vertical(J, W) @ np.r_[1.0, R[:2, :2] @ first.local]

    effort = Y @ law.theta + (1 - phase[:-1]) * load(prev) + phase[:-1] * load(end)
    if not np.isfinite(effort).all() or abs(effort).max() > LIMIT:
        raise ValueError("carrier effort bound")
    if command is not None:
        a.origin = a.ticks
        step = np.zeros(len(a.rest))
        step[a.hide] = command

        def act(when):
            z = min(1.0, when / duration)
            return step * z**3 * (10 + z * (-15 + 6 * z)), step * 30 * z * z * (
                z - 1
            ) ** 2 / duration

        a.aux = act
    s.execute(Motion(q[:-1], v[:-1], effort), steps)
    return end


WIDTH = 420


def window(s):
    a = s.b
    return np.array(a.allq[-WIDTH:]), np.array(a.allu[-WIDTH:])


def measure(body, first, ix, off, base, now):
    """Change of the predicted gravitational moment about the flange axis."""
    cross = np.array([-first.local[1], first.local[0]])

    def one(pair):
        q, u = pair
        w = np.sin(np.pi * (np.arange(len(q)) + 0.5) / len(q)) ** 2
        w /= w.sum()
        R = body.forward(w @ q[:, ix])[1][-1]
        return 9.81 * first.mass * (cross @ R[2, :2]), w @ u[:, off]

    f0, u0 = one(base)
    f1, u1 = one(now)
    return f1 - f0, u1 - u0


def endpoint(body, prev, goal, up):
    for seed in (prev, np.zeros(len(prev))):
        try:
            end = pose(body, seed, goal, up)
            if max(abs(end)) <= 1.0:
                return end
        except ValueError:
            pass
    # Docking constrains XYZ. Allow a small residual tilt at a joint limit.
    if not np.any(up):

        def mismatch(q):
            p, R, _, _ = geometry(body, body.n, q)
            return np.r_[p - goal, 0.015 * R[2, :2]]

        r = least_squares(
            mismatch, np.clip(prev, -0.995, 0.995), bounds=(-0.999, 0.999)
        )
        if (
            np.linalg.norm(r.fun[:3]) < 0.0004
            and np.linalg.norm(r.fun[3:]) < 0.015 * 0.065
            and body.forward(r.x)[1][-1, 2, 2] > 0
        ):
            return r.x
    raise ValueError("carrier travel bound or IK failure")


def feasible(body, prev, goal, up, both):
    for factor in (1.0, 0.75, 0.50, 0.25):
        choices = []
        for sign in (1.0, -1.0) if both else (1.0,):
            candidate = sign * factor * up
            try:
                end = endpoint(body, prev, goal, candidate)
                choices.append((max(abs(end)), candidate))
            except ValueError:
                pass
        if choices:
            return min(choices, key=lambda pair: pair[0])[1]
    raise ValueError("no reachable tilt")
