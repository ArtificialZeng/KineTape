"""Controller with one empty motion and one pickup at an unknown link."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from .identify import fit, forward, improve, matvec, neighbors, record, sweep, tare
from .load import solve


def body(n, play):
    raw = play(sweep(1, n, size=max(1700, 48 * n * n), amplitude=0.185))
    c, h, w, costs = fit(raw)
    best = None
    for P in neighbors(costs, n):
        cc, hh, ww, err = improve(raw, P, c, h, w)
        if np.isfinite(err) and (best is None or err < best[-1]):
            best = (P, cc, hh, ww), tare(raw), err
        if err < 0.65e-6:
            break
    if best is not None and best[-1] < 6.0e-6:
        return best
    return None


def join(records):
    return tuple(np.concatenate(y, axis=0) for y in zip(*records))


def history(model, load, raw, bias):
    P, c, h, w = model
    _err, theta, path, p, ax, _strength, b = load
    q, R, d = record(raw, bias)
    delta = forward(q, P, h, w)
    v = (1 - theta) / theta * (c - d - matvec(R, delta + c))
    nominal = d + matvec(R, p + forward(q, P, b, w)) - p
    S = R
    for j in path:
        S = S @ Rotation.from_rotvec(q[:, j, None] * w[j]).as_matrix()
    slip = np.einsum("ti,ti->t", v - nominal, S @ ax)
    return q, R, v, slip


def install(model, bias, play, goal=None, project=True):
    n = len(model[0])
    u = sweep(78, n, size=1060, amplitude=0.055, rate=9)
    chunks = []
    track = []
    prev = None
    begin = 0
    guided = False
    for end in [300, 455, 580, 695, 835]:
        chunks.append(play(u[begin:end]))
        begin = end
        raw = join(chunks)
        load, _candidates = solve(raw, model, project, bias)
        err, theta, path, _p, _ax, strength, _b = load
        valid = 0.04 < theta < 0.65 and err < 8.0e-6 and strength > 1.0e-5
        agree = prev is not None and path == prev[2] and abs(prev[1] - theta) < 0.004
        track.append([end, theta, path, err, strength, guided])
        if valid and agree:
            break
        if valid and goal is not None and not guided:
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


def profile(start, stop, length=455):
    t = np.clip(np.arange(length) / 135, 0, 1)
    return start + (stop - start) * (t**3 * (10 - 15 * t + 6 * t**2))[:, None]


def deliver(model, setup, goal, play, bias):
    load, J, first, cmd = setup
    theta = load[1]
    n = len(cmd)
    trace = []
    q = np.zeros(n)
    Q, Rot, Y, s = history(model, load, first, bias)
    slip = np.mean(s[-20:])
    v = np.mean(Y[-20:], axis=0) - J @ np.mean(Q[-20:], axis=0)

    W = np.linalg.lstsq(
        np.column_stack((Q, s)), Rotation.from_matrix(Rot).as_rotvec(), rcond=1.0e-5
    )[0][:-1].T
    T = np.eye(3)
    P, c, h, w = model
    _, _, path, p, ax, _, b = load

    def position(qs):
        d = forward(qs, P, b - h, w)
        S = np.broadcast_to(np.eye(3), (len(qs), 3, 3))
        for port in path:
            S = S @ Rotation.from_rotvec(qs[:, port, None] * w[port]).as_matrix()
        turn = Rotation.from_rotvec((qs - q) @ W.T).as_matrix()
        return (1 - theta) * matvec(T @ turn, p - c + d + slip * (S @ ax))

    samples = len(first[0])
    displacement = np.zeros(3)
    for j in range(9):
        dif = np.eye(n) * 0.0001
        J = (position(q + dif) - position(q - dif)).T / 0.0002
        prev = T
        # Track position from the very first loaded sample.
        reg = np.vstack((J, np.eye(n) * 0.0035))
        mn = np.maximum(-0.83 - q, -0.28)
        mx = np.minimum(0.83 - q, 0.28)
        step = lsq_linear(reg, np.r_[goal - v, np.zeros(n)], bounds=(mn, mx)).x
        target = np.clip(q + step, -0.83, 0.83)
        leg = play(profile(cmd, target))
        samples += len(leg[0])
        cmd = target
        obs = leg if j else join([first, leg])
        actual, D, y = record(obs)
        displacement += T @ y[-1]
        T = T @ D[-1]
        delta = forward(actual[-1:], P, h, w)[0]
        measured = (1 - theta) / theta * (c - displacement - T @ (c + delta))
        nominal = displacement + T @ (p + forward(actual[-1:], P, b, w)[0]) - p
        S = T
        for port in path:
            S = S @ Rotation.from_rotvec(actual[-1, port] * w[port]).as_matrix()
        offset = (measured - nominal) @ (S @ ax)
        dist = np.linalg.norm(goal - measured)
        trace.append((samples, measured, dist, offset, actual[-1]))
        if dist < 0.00048:
            return "stop", trace
        dq = actual[-1] - q
        if j and abs(offset - slip) < 0.001:
            dr = Rotation.from_matrix(prev.T @ T).as_rotvec()
            W = W + 0.9 * np.outer(dr - W @ dq, dq) / max(dq @ dq, 1.0e-9)
        q, v, slip = actual[-1], measured, offset
    return "budget", trace


def reserve(raw, theta, prefix, legs):
    sd = np.sqrt(np.mean(np.var(raw[2][-80:], axis=0, ddof=1)))
    spans = np.array([prefix + 455] + [455] * (legs - 1))
    return (
        3.0
        * sd
        * 0.002**2
        * np.sqrt(np.sum(spans**3 - spans) / 12)
        * (1.0 - theta)
        / theta
    )
