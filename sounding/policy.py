"""Decide what can be known, pose for one internal range if necessary, then transport."""

from dataclasses import dataclass
from itertools import product

import numpy as np
from scipy.signal import fftconvolve

from catfall.motion import DURATION, HZ, smooth, sweep
from moor.infer import Law, estimate
from moor.plan import anchor, curve, steer_path, xy
from moor.policy import ROUNDS, Action
from spindle.policy import Wait

from .inverse import Map, fit


@dataclass
class Knowledge:
    law: Law
    body: Map
    pickup: np.ndarray
    last: np.ndarray
    seconds: int


def detect(obs, acc):
    # Remove smooth motion locally before combining a position kink with an
    # acceleration impulse. Acceleration frame zero is centered at pose one.
    def match(y, r, degree, template):
        t = np.arange(-r, r + 1) / r
        Q = np.linalg.qr(t[:, None] ** np.arange(degree + 1))[0]
        w = template(t)
        f = fftconvolve(y, (w - Q @ (Q.T @ w))[:, None], mode="valid", axes=0)
        mag = np.linalg.norm(f, axis=1)
        return np.pad(mag / max(np.median(mag), 1.0e-12), r)

    v = match(obs[1:-1], 8, 6, np.abs)
    force = match(acc[:, None], 4, 4, lambda t: (t == 0).astype(float))
    combined = np.hypot(v, force)
    return int(combined.argmax()) + 1, float(combined.max())


def discover(n, goal, observe):
    u = sweep(n)
    history = []
    pos = np.empty((0, n + 1))
    acc = np.empty(0, dtype=complex)
    last = None
    for sec in range(6, DURATION + 1):
        y, a = observe(u[len(pos) : sec * HZ])
        pos = np.vstack((pos, y))
        acc = np.r_[acc, a]
        t, signal = detect(pos, acc)
        row = {"seconds": sec, "event": t, "contrast": signal}
        history.append(row)
        old, last = last, None
        try:
            if signal < 5.0:
                raise Wait("impulse")
            e = estimate(pos, t, u[: len(pos)])
            model = fit(pos, acc, t, e)
            last = (t, e, model)
            if old is None or old[0] != t:
                raise Wait("confirm")
            before, prev = old[1:]
            if model.site != prev.site or np.any(model.parent != prev.parent):
                raise Wait("structure")
            change = abs(e.cargo - before.cargo)
            # Check stability in the two coordinates that set metric travel.
            c = model.delta * (model.h or 1.0)
            prior = prev.delta * (prev.h or 1.0)
            risk = (
                abs(goal) * abs(prior / c - 1) + abs(c) * np.linalg.norm(change) * 0.35
            )
            row.update(risk=float(risk))
            if risk > 0.0007 or max(change) > 0.009:
                raise Wait("precision")
            row["state"] = "range" if model.h is None else "direct"
            return history, Knowledge(e, model, pos[t], pos[-1], sec)
        except Wait as ex:
            row["state"] = str(ex)
    return history, None


def ray(k, q):
    u = k.body.delta * (1 + q @ k.law.cargo)
    v = k.body.center + q @ k.body.slopes
    return u, v


def strength(u, v):
    # Minimum sensitivity over every h>=0, with sign encoding a folded ray.
    return np.where(
        abs(v) < 1.0e-12,
        abs(u),
        -(u.conjugate() * v).real / np.maximum(abs(v), 1.0e-12),
    )


def pose(k):
    corners = np.array(list(product([-0.38, 0.38], repeat=len(k.law.cargo))))
    points = np.vstack((np.zeros(len(k.law.cargo)), corners))
    rates = strength(*ray(k, points))
    j = rates.argmax()
    if rates[j] <= 1.0e-6:
        raise Wait("unobservable")
    return points[j]


def resolve(u, v, r):
    if abs(u) < 1.0e-7 or r <= 0:
        raise Wait("weak")
    ax = v / u
    d = (r / abs(u)) ** 2 - ax.imag**2
    if d <= 0 or ax.real - np.sqrt(d) > 0:
        raise Wait("ambiguous")
    h = float(ax.real + np.sqrt(d))
    if h <= 0:
        raise Wait("negative")
    return h


def transition(start, end, lag):
    t = np.arange(1, HZ + 1) / HZ
    way = smooth(t)[:, None] + 30 * (t**2 * (1 - t) ** 2)[:, None] * lag
    path = start + way * (end - start)
    return np.vstack([np.clip(path, -1, 1), np.tile(end, (2 * HZ, 1))])


def measure(k, move, ping, mode, log, random_pose=None):
    if k.body.h is not None:
        return k.body.h, k.last
    if mode == "abstain":
        raise Wait("unobservable")
    x = k.last
    if mode != "instant":
        q = pose(k) if mode == "active" else np.zeros(len(x) - 1)
        if mode == "random":
            q = random_pose
        x = move(transition(x[1:], q, k.law.lag))[-1]
    u, v = ray(k, x[1:])
    gain = float(strength(u, v))
    log.update(gain=gain, read_pose=x.tolist(), u=[u.real, u.imag], v=[v.real, v.imag])
    if mode == "active" and gain <= 1.0e-6:
        raise Wait("unobservable")
    distance = ping()
    log.update(distance=distance)
    return resolve(u, v, distance), x


def target(k, goal, turn, h):
    # The input is in metres in world XY. Convert it to the cargo's unknown
    # rotating home frame using only the inferred scale and phase.
    phi = k.pickup[0]
    e = k.law
    z = 1 + e.cargo @ k.pickup[1:] + goal * np.exp(-1j * phi) / (h * k.body.delta)
    V, peak = anchor(e.cargo, z, turn)
    room = 0.975 - peak
    for angle in [0.0, turn]:
        w = z * np.exp(-1j * angle)
        curve(e, V @ xy(w - 1), room, V, w)
    return Action(e, phi, z, V, room)


def deliver(action, last, follow):
    e = action.law
    q = action.V @ xy(action.radius - 1)
    yaw = follow(transition(last[1:], q, e.lag))
    history = [float(yaw)]
    for _ in range(ROUNDS):
        gap = action.heading - yaw
        if abs(gap) < 0.001:
            break
        try:
            cmd, _, _ = steer_path(e, q, 0.96 - abs(q), gap)
        except Wait:
            break
        yaw = follow(cmd)
        history.append(float(yaw))
    return history
