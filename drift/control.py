"""Body inferred from a three-target survey. No engine state access."""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from chord.drive import DT, derivative, torques
from chord.metric import inertia
from chord.world import build, predict

from .survey import turns

SLEW = 540
QUERY = 120
FINISH = 600


def activation(u, lag, start):
    decay = np.exp(-DT / lag)
    a = np.empty((len(u) + 1, len(lag)))
    a[0] = start
    for i, v in enumerate(u):
        a[i + 1] = v + decay * (a[i] - v)
    return a


def reach(body, base, R, goal):
    model, z, _d, _ = body
    n = len(base)
    goal = (
        R
        @ Rotation.from_rotvec(
            0.45 * Rotation.from_matrix(R.T @ goal).as_rotvec()
        ).as_matrix()
    )
    path = base.copy()
    t = np.clip(np.arange(SLEW)[:, None] / 350.0, 0.0, 1.0)
    fade = t * t * (3 - 2 * t)
    # A zero-momentum first approximation, updated along the shape path.
    for _ in range(4):
        q = base + np.linspace(0.0, 1.0, 25)[:, None] * (path - base)
        H = inertia(model, z, q)[:, :3]
        J = -np.linalg.solve(H[:, :, :3], H[:, :, 3:])
        seq = R.copy()
        for W in Rotation.from_rotvec(
            (J[1:] + J[:-1]) @ (path - base) / 48.0
        ).as_matrix():
            seq = seq @ W
        error = Rotation.from_matrix(seq.T @ goal).as_rotvec()
        dx = lsq_linear(
            np.vstack((J[-1], 0.008 * np.eye(n))),
            np.r_[error, np.zeros(n)],
            bounds=(-0.79 - path, 0.79 - path),
        ).x
        path = np.clip(path + dx, -0.79, 0.79)
    return base + fade * (path - base)


def diagnose(body, prior, u, raw):
    """Compare virtual drive torques with the torques reconstructed from motion."""
    model, z, d, _ = body
    k, c, a, t = d[:, :4].T
    q = raw[0]
    v = derivative(q)
    m = len(q)
    act = activation(u, t, prior)[:-1]
    eff = act + ((1 - np.exp(-DT / t)) ** 2 / 3) * (u - act)
    force = torques(model, z, raw) + a * derivative(v)
    nominal = k * (eff - q) - c * v

    def filt(x):
        return gaussian_filter1d(x, 4, axis=0)[22:-22:2]

    # Healthy observation residual in equivalent units of motor error.
    res = filt((force - nominal) / k)
    total = (res**2).sum(0)
    j = int(np.argmax(total))
    when = np.arange(1, min(m - 24, SLEW))
    ticks = np.arange(m)[:, None]
    before = ticks < when
    off = -nominal[:, j, None] / k[j]
    drop = np.sum((res[:, j, None] - filt(np.where(before, 0.0, off))) ** 2, 0)
    age = np.maximum(0, ticks - when)
    latch = u[when - 1, j]
    stuck = latch + (act[when, j] - latch) * np.exp(-DT * age / t[j])
    stuck += ((1 - np.exp(-DT / t[j])) ** 2 / 3) * (latch - stuck)
    hold = np.sum(
        (res[:, j, None] - filt(np.where(before, 0.0, stuck - eff[:, j, None]))) ** 2, 0
    )
    losses = np.stack([drop, hold])
    p, w = np.unravel_index(losses.argmin(), losses.shape)
    gain = 1.0 - losses[p, w] / max(1.0e-14, total[j])
    signal = np.sqrt(total[j] / len(res))
    mode = ("off", "stale")[p]
    if gain < 0.55 or signal < 0.000070:
        mode = "normal"
    return {
        "mode": mode,
        "port": j if mode != "normal" else -1,
        "at": int(when[w]) if mode != "normal" else -1,
        "gain": float(gain),
        "signal": float(signal),
        "errors": total,
        "loss": losses.min(1),
    }


def probe(body, base, verdict, policy, R, goal):
    enabled = policy == "always" or (
        policy == "ask"
        and (
            verdict["mode"] == "normal"
            or verdict["gain"] < 0.90
            or np.max(verdict["loss"]) < 3 * np.min(verdict["loss"])
        )
    )
    action = np.tile(base, (QUERY, 1))
    if enabled:
        model, z, _, _ = body
        H = inertia(model, z, base[None])[0, :3]
        J = -np.linalg.solve(H[:, :3], H[:, 3:])
        # Move toward the task goal while exciting every functioning motor.
        n = len(base)
        signs = 2 * ((np.arange(2**n)[:, None] >> np.arange(n)) % 2) - 1
        steps = 0.039 * signs
        error = Rotation.from_matrix(R.T @ goal).as_rotvec()
        delta = steps[np.argmin(np.linalg.norm(steps @ J.T - 0.26 * error, axis=1))]
        s = np.minimum(1.0, np.arange(QUERY) / 66.0)
        action += np.outer(s * s * (3 - 2 * s), delta)
    return action, enabled


def state(body, prior, u, raw, hyp):
    model, z, d, _ = body
    q, att, _ = raw
    j = hyp["port"]
    used = u.copy()
    drives = d.copy()
    if hyp["mode"] == "off":
        drives[j, :2] = 0.0
    if hyp["mode"] == "stale":
        h = hyp["at"]
        used[h:, j] = used[h - 1, j]
    a = activation(used, d[:, 3], prior)
    # Endpoint rate extrapolation from a one-sided cubic.
    t = np.arange(-9, 1)
    inv = np.linalg.pinv(t[:, None] ** np.arange(4))
    x = inv @ q[-10:]
    v = x[1] / DT
    H = inertia(model, z, x[0][None])[0, :3]
    omega = -np.linalg.solve(H[:, :3], H[:, 3:] @ v)
    world = build(model, z, drives)
    pos, R, rates = predict(world, used[-1:], x[0], omega, v, a[-2])
    return world, pos[-1], turns(att[-1]) @ R[-1], rates[-1, 3:], a[-1], used[-1]


def finish(body, prior, u, raw, hyp, goal, shared=False):
    model, z, _, _ = body
    world, q, R, v, a, base = state(body, prior, u, raw, hyp)
    n = len(q)
    avail = np.arange(n) != hyp["port"]
    t = np.clip((np.arange(FINISH)[:, None] - np.arange(3) * 120.0) / 120.0, 0.0, 1.0)
    B = t**3 * (10 + t * (-15 + 6 * t))
    B[:, :-1] -= B[:, 1:]
    H = inertia(model, z, q[None])[0, :3]
    omega = -np.linalg.solve(H[:, :3], H[:, 3:] @ v)
    calls = 0

    def evaluate(x):
        nonlocal calls
        calls += 1
        tape = np.tile(base, (FINISH, 1))
        tape[:, avail] += B @ (x.reshape(3, -1) - base[avail])
        turns = []
        for j in range(-1, n if shared else 0):
            command = tape.copy()
            if j >= 0:
                command[:, j] = base[j]
            _, T, _ = predict(world, command, q, omega, v, a)
            turns.append(R @ T)
        selected = np.concatenate([T[[500, 550, 600]] for T in turns])
        delta = Rotation.from_matrix(goal.T @ selected).as_rotvec().ravel()
        return np.linalg.norm(delta), delta, tape, np.stack(turns)

    x = np.tile(base[avail], 3)
    point = best = evaluate(x)
    for _ in range(7):
        if best[0] < 0.00028:
            break
        r = point[1]
        J = np.column_stack(
            [(evaluate(x + h)[1] - r) / 0.0002 for h in 0.0002 * np.eye(len(x))]
        )
        dx = lsq_linear(
            np.vstack((J, 0.0017 * np.eye(len(x)))),
            np.r_[-r, np.zeros(len(x))],
            bounds=(-0.84 - x, 0.84 - x),
        ).x
        x = np.clip(x + dx, -0.84, 0.84)
        point = evaluate(x)
        if point[0] < best[0]:
            best = point
    return best[2], best[3], calls * (1 + n if shared else 1)
