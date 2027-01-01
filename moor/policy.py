"""The controller sees positions during discovery and one yaw at each stroke end."""

from dataclasses import dataclass

import numpy as np

from catfall.identify import capture
from catfall.motion import DURATION, HZ, smooth, sweep
from spindle.policy import Wait

from .infer import Law, estimate
from .plan import anchor, curve, steer_path, xy

FINAL = 0.008
ANGLE = 0.006
GUARD = 0.01
ROUNDS = 8


@dataclass
class Action:
    law: Law
    heading: float
    radius: complex
    V: np.ndarray
    room: np.ndarray


def prepare(obs, t, law, previous, goal, turn):
    dock = obs[t, 1:]
    capture_radius = 1 + law.cargo @ dock
    if abs(capture_radius) < 0.10:
        raise Wait("radius")
    z = capture_radius * (1 + goal)
    V, peak = anchor(law.cargo, z, turn)
    room = 0.975 - peak
    for phase in (0.0, turn):
        w = z * np.exp(-1j * phase)
        q = V @ xy(w - 1)
        curve(law, q, room, V, w)
    # Check the *task* at a sequence of headings, without fixing the latent masses.
    mult = (1 + goal) * np.exp(-1j * np.linspace(0.0, turn, 17))
    settings = xy(capture_radius * mult - 1) @ V.T
    jac = settings - np.outer(mult, dock)
    f, g = np.split(law.factor, 2)
    local = 3.5 * np.linalg.norm(jac @ (f + 1j * g), axis=1)
    old = abs(1 - mult + jac @ previous.cargo)
    risk = float(np.max(old + local) / abs(capture_radius))
    return Action(law, float(obs[t, 0]), z, V, room), risk


def discover(n, goal, turn, move):
    commands = sweep(n)
    obs = np.zeros((0, n + 1))
    history = []
    last = None
    for sec in range(6, DURATION + 1):
        obs = np.vstack((obs, move(commands[len(obs) : sec * HZ])))
        t, signal = capture(obs)
        row = {"seconds": sec, "index": t, "contrast": signal}
        history.append(row)
        prior, last = last, None
        try:
            if signal < 2.4:
                raise Wait("impulse")
            law = estimate(obs, t, commands[: len(obs)])
            last = (t, law)
            if prior is None or t != prior[0]:
                raise Wait("confirm")
            action, risk = prepare(obs, t, law, prior[1], goal, turn)
            row.update(risk=risk)
            if risk > 0.006:
                raise Wait("precision")
            row["state"] = "go"
            return history, action
        except Wait as ex:
            row["state"] = str(ex)
    return history, None


def deliver(action, count, follow):
    e = action.law
    q = action.V @ xy(action.radius - 1)
    rest = np.tile(q, (2 * HZ, 1))
    tail = sweep(len(q))[count : count + HZ]
    taper = smooth(np.arange(HZ) / HZ)[:, None]
    mix = (1 - taper) * np.pad(tail, ((0, HZ - len(tail)), (0, 0))) + taper * q
    yaw = follow(np.vstack((mix, rest)))
    history = [{"to": yaw}]
    for _ in range(ROUNDS):
        gap = action.heading - yaw
        if abs(gap) < 0.001:
            break
        try:
            cmd, phase, _ = steer_path(e, q, 0.96 - abs(q), gap)
        except Wait:
            break
        yaw = follow(cmd)
        history.append({"to": yaw, "forecast": phase})
    return history


def tracking(yaw, w, V, lag):
    """Comparator. Read yaw at 400 Hz and compensate the estimated drive lag."""
    start = yaw
    speed = 0.0

    def apply(ref, angle):
        nonlocal speed, yaw
        if angle is not None:
            speed = 0.9 * speed + 0.1 * (angle - yaw) * HZ
            yaw = angle
        z = w * np.exp(-1j * (yaw - start))
        delta = V @ xy(z - 1) + lag * speed * (V @ xy(-1j * z))
        return np.clip(ref + delta, -1.0, 1.0)

    return apply


def pivot(action, turn, yaw, follow, mode="lift"):
    e = action.law
    V = action.V
    log = []
    for _ in range(ROUNDS):
        gap = action.heading + turn - yaw
        if abs(gap) < 0.002:
            break
        w = action.radius * np.exp(-1j * (yaw - action.heading))
        q = V @ xy(w - 1)
        try:
            cmd, phase, power = steer_path(e, q, action.room, gap, V, w, mode)
        except Wait as ex:
            return log, str(ex)
        servo = tracking(yaw, w, V, e.lag) if mode == "servo" else None
        yaw = follow(cmd, servo)
        log.append({"to": yaw, "forecast": phase, "power": power})
    return log, "done" if abs(action.heading + turn - yaw) < 0.002 else "budget"
