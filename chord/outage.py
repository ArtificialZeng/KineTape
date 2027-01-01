"""Plan an attitude change before one port loses power."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from orbital.inverse import prep
from pivot.body import choose, empty
from skate.policy import stimulus

from .planner import empty_model
from .world import build, predict

END = 600


def learn(n, play, guide):
    command = empty(n)
    free = play(command)
    rec = choose(free)
    if rec is None:
        return None
    pin = guide(1.32 * stimulus(free))
    cal = prep(rec, free, pin)
    z, drives = empty_model(rec, cal, free, command)
    return rec, cal, z, drives


def tape(x, available, n):
    t = np.clip((np.arange(END)[:, None] - np.arange(3) * 120.0) / 120.0, 0.0, 1.0)
    smooth = t**3 * (10 + t * (-15 + 6 * t))
    basis = smooth.copy()
    basis[:, :-1] -= smooth[:, 1:]
    u = np.zeros((END, n))
    u[:, available] = basis @ x.reshape(3, -1)
    return u


def error(R, goal):
    return Rotation.from_matrix(goal.T @ R).as_rotvec()


def plan(learned, dead, goal, mode="full"):
    rec, cal, z, drives = learned
    n = len(drives)
    if mode not in ("full", "powered", "linear"):
        raise ValueError(mode)
    if np.min(drives[:, :4]) <= 0:
        raise ValueError("nonpositive drive estimate")
    avail = np.setdiff1d(np.arange(n), dead)
    d = drives.copy()
    if mode != "powered":
        d[dead, :2] = 0.0
    world = build(rec[0], z, d)
    calls = 0

    def evaluate(x):
        nonlocal calls
        calls += 1
        u = tape(x, avail, n)
        q, R, v = predict(world, u, omega=cal[2])
        delta = error(R[[500, 550, 600]], goal).ravel()
        return np.linalg.norm(delta), delta, u, q, R, v

    x = np.zeros(3 * len(avail))
    point = evaluate(x)
    best = point
    track = []
    for _ in range(6):
        _e, r = point[:2]
        J = np.column_stack(
            [(evaluate(x + v)[1] - r) / 0.0002 for v in 0.0002 * np.eye(len(x))]
        )
        H = np.vstack((J, 0.002 * np.eye(len(x))))
        dx = lsq_linear(H, np.r_[-r, np.zeros(len(x))], bounds=(-0.80 - x, 0.80 - x)).x
        x = np.clip(x + dx, -0.80, 0.80)
        point = evaluate(x)
        track.append(point[0])
        if point[0] < best[0]:
            best = point
        if mode == "linear" or best[0] < 0.00030:
            break
    return best[2:], track, calls
