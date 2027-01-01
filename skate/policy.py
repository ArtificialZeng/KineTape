"""First flight with a selectable guide, unknown slider and no external readings."""

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from pivot.body import choose, empty
from pivot.geometry import fit_lines, load
from pivot.policy import probe
from weave.identify import dd, forward, matvec, record, sweep
from weave.load import design
from weave.policy import join, profile

from .identify import solve
from .spring import DT, identify
from .watch import forecast, hold, inspect


def missing(model, free):
    q, R, _ = record(free)
    P, _, h, w = model
    scores = []
    for _, _, L, _ in design(q, R, h, w, P):
        A = dd(L).reshape(-1, L.shape[-1])
        scores.append(
            float(
                np.std(
                    A[:, 0]
                    - A[:, 1:] @ np.linalg.lstsq(A[:, 1:], A[:, 0], rcond=None)[0]
                )
            )
        )
    return min(scores)


def rotation(att):
    return Rotation.from_quat(att, scalar_first=True).as_matrix()


def spin(att):
    rot = rotation(att[[-8, -1]])
    return Rotation.from_matrix(rot[0].T @ rot[1]).as_rotvec() / (7 * DT)


def stimulus(free):
    q, R, _ = record(free)
    W = np.linalg.lstsq(q, Rotation.from_matrix(R).as_rotvec(), rcond=None)[0].T
    T = np.linalg.svd(W, full_matrices=False)
    B = T[2].T / np.maximum(T[1], 0.07)
    z = sweep(71, 3, size=510, amplitude=1.0, rate=3.5) @ B.T
    return 0.053 * z / np.max(abs(z))


def carry(
    model, body, spring, first, cmd, goal, V, omega, play, info, bias, update=True
):
    P, c, h, w = model
    _, theta, path, p, ax, _, b = body
    _, _, _, shift, slip = spring
    Q, att, _ = first
    ref = rotation(att[0])
    t = DT * np.arange(len(Q))
    angles = Rotation.from_matrix(ref.T @ rotation(att)).as_rotvec()
    W = np.linalg.lstsq(
        np.column_stack((Q, slip)), angles - t[:, None] * omega, rcond=1.0e-5
    )[0][:-1].T
    n = len(P)
    T = np.eye(3)
    q = np.zeros(n)
    clock = 0.0
    trace = []
    events = []
    predictions = []
    info.update(events=events, predictions=predictions)
    inputs = [first]
    initial = omega.copy()
    leg = 455

    def at(qs, A, time, distance=None):
        d = forward(qs, P, b - h, w)
        z = np.broadcast_to(ax, d.shape)
        for j in path[::-1]:
            z = Rotation.from_rotvec(qs[:, j, None] * w[j]).apply(z)
        distance = shift if distance is None else distance
        return V * time + (1 - theta) * (matvec(A, p - c + d + distance * z) - (p - c))

    def predict(qs, dt):
        a = Rotation.from_rotvec((qs - q) @ W.T + omega * dt).as_matrix()
        return at(qs, T @ a, clock + dt)

    for j in range(9):
        dt = (leg + (len(Q) if j == 0 else 0)) * DT
        horizon = dt + 0.10
        dq = 1.0e-4 * np.eye(n)
        target = q.copy()
        low = np.maximum(-0.83, q - 0.28)
        high = np.minimum(0.83, q + 0.28)
        for _ in range(3):
            J = (
                predict(target + dq, horizon) - predict(target - dq, horizon)
            ).T / 0.0002
            error = goal - predict(target[None], horizon)[0]
            reg = np.vstack((J, np.eye(n) * 0.0035))
            dx = lsq_linear(
                reg, np.r_[error, np.zeros(n)], bounds=(low - target, high - target)
            ).x
            target = np.clip(target + dx, low, high)
            if np.linalg.norm(error) < 1.0e-5:
                break
        obs = play(profile(cmd, target, leg))
        cmd = target
        clock += dt
        T1 = ref.T @ rotation(obs[1][-1])
        w1 = spin(obs[1])
        q1 = obs[0][-1]
        inputs.append(obs)
        all_obs = join(inputs)
        err, a, z = forecast(
            model, info["geo"], all_obs, bias, body, spring, initial, events
        )
        begin = len(z) - leg
        when, amount, rms = inspect(err, a, begin, spring, theta)
        proposals = [(when, amount)]
        if callable(update):
            proposals = update(err, a, begin, spring, theta)
            amount = sum(x for _, x in proposals)
        applied = update and abs(amount) > 0.0017
        if applied:
            shift += amount
            events.extend(proposals)
            err, a, z = forecast(
                model, info["geo"], all_obs, bias, body, spring, initial, events
            )
        _, _, after = inspect(err, a, begin, spring, theta)
        predictions.append((when, amount, rms, after, z[-1]))
        future = DT * np.arange(101)
        angles = T1 @ Rotation.from_rotvec(future[:, None] * w1).as_matrix()
        guesses = np.tile(q1, (101, 1))
        path0 = p - c + forward(q1[None], P, b - h, w)[0]
        extrap = hold(z, shift, spring, angles, path0, T1.T @ a[-1])
        y = at(guesses, angles, (clock - DT + future)[:, None], extrap[:, None])
        error = np.linalg.norm(y - goal, axis=1).max()
        trace.append((clock, y[0], error, q1, w1, y[-1]))
        if error < 0.00054 and (not update or after < 2.25):
            return "stop", trace
        if j:
            delta = q1 - q
            turn = Rotation.from_matrix(T.T @ T1).as_rotvec() - 0.5 * (omega + w1) * dt
            W += 0.87 * np.outer(turn - W @ delta, delta) / max(delta @ delta, 1.0e-8)
        q, T, omega = q1, T1, w1
    return "budget", trace


def policy(n, goal, play, guide, pickup, arm="adaptive"):
    free = play(empty(n))
    return decide(free, choose(free), n, goal, play, guide, pickup, arm)


def decide(free, rec, n, goal, play, guide, pickup, arm):
    info = {}
    if not rec:
        return "empty", info
    model, bias, _ = rec
    score = missing(model, free)
    use = score < 0.000085
    info.update(score=score, rec=rec, need=use)
    if arm == "never":
        use = False
    if use or arm == "always":
        pin = guide(stimulus(free))
        geo, normal = solve(model, free, pin, bias)
        omega = spin(pin[1])
        velocity = normal * (normal @ np.cross(omega, model[1] - geo[1]))
        info.update(normal=normal)
    else:
        geo = fit_lines(model, free, None)
        velocity = omega = np.zeros(3)
    info.update(geo=geo, omega=omega)
    if geo[3] < 2 * n:
        return "rank", info
    pickup()
    records = []
    prev = None
    u = probe(n)
    track = []
    info.update(track=track)
    start = 0
    for end in [370, 505, 685, 875]:
        records.append(play(u[start:end]))
        start = end
        obs = join(records)
        est, _ = load(model, geo, obs, bias)
        if not (0.04 < est[1] < 0.65 and est[5] > 1.0e-5):
            prev = None
            continue
        body, spring, _res = identify(model, geo, obs, bias, est, omega)
        _, theta, path, p, ax, _, _ = body
        gamma, k, at, amp, _z = spring
        track.append([end, body[0], theta, path, p, gamma, k, at, ax * amp])
        valid = body[0] < 6.0 and 0.04 < theta < 0.65 and 0.001 < abs(amp) < 0.04
        if (
            valid
            and prev is not None
            and path == prev[3]
            and abs(theta - prev[2]) < 0.003
            and np.linalg.norm(ax * amp - prev[8]) < 0.00045
        ):
            break
        prev = track[-1] if valid else None
    else:
        return "withhold", info
    V = velocity + np.cross(omega, theta * (p - model[1]))
    info.update(body=body, spring=spring, V=V, obs=obs, cmd=u[end - 1])
    if arm == "prepare":
        return "ready", info
    state, trace = carry(
        model,
        body,
        spring,
        obs,
        u[end - 1],
        goal,
        V,
        omega,
        play,
        info,
        bias,
        arm != "frozen",
    )
    info.update(trace=trace)
    return state, info
