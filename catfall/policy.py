"""Only the task, number of ports and observed positions cross this interface."""

import numpy as np

from spindle.policy import Wait

from .identify import capture, identify
from .motion import DURATION, HZ, smooth, sweep
from .steer import plane, terminal, turn

POSITION = 0.008
ANGLE = 0.006
GUARD = 0.005
DECAY = 0.0009
MAX_TURNS = 8


def disagreement(e, q, q0, goal):
    masks = e.paths * e.axes
    leaves = sorted(set(range(len(q))) - set(e.parent))
    pickup = 1 + masks[e.tip] @ q0
    target = np.where(np.array(leaves) == e.tip, goal, -goal)
    return float(max(abs(masks[leaves] @ (q - q0) / pickup - target)))


def survey(n, goal, move):
    obs = np.zeros((0, n + 1))
    past = None
    log = []
    for sec in range(6, DURATION + 1):
        obs = np.vstack((obs, move(sweep(n)[len(obs) : sec * HZ])))
        t, signal = capture(obs)
        row = {"seconds": sec, "t": t, "jump": signal}
        log.append(row)
        before = past
        past = None
        try:
            if signal < 2.4:
                raise Wait("event")
            e = identify(obs, t)
            q0 = obs[t, 1:]
            risk, q = terminal(e, q0, goal)
            row.update(decay=float(e.decay), risk=risk)
            past = (t, e)
            if (
                before is None
                or before[0] != t
                or before[1].tip != e.tip
                or not np.array_equal(before[1].parent, e.parent)
            ):
                raise Wait("confirm")
            prior = before[1]
            if min(e.decay, prior.decay) > DECAY:
                row["state"] = "drag"
                return log, e, q
            if max(abs(e.decay), abs(prior.decay)) > DECAY:
                raise Wait("bearing")
            row["prior"] = disagreement(prior, q, q0, goal)
            if risk + row["prior"] > POSITION:
                raise Wait("precision")
            plane(e, q)
            row["state"] = "go"
            return log, e, q
        except Wait as exc:
            row["state"] = str(exc)
    return log, None, None


def approach(q, count, heading):
    # Blend the rest of the survey into the inferred terminal shape.
    h = HZ
    remaining = sweep(len(q))[count : count + h]
    pad = np.pad(remaining, ((0, h - len(remaining)), (0, 0)))
    w = smooth(np.arange(h) / h)[:, None]
    return heading(np.vstack((pad * (1 - w) + q * w, np.tile(q, (int(2.75 * h), 1)))))


def steer(e, q, yaw, target, heading, idle=True):
    route = []
    for _ in range(MAX_TURNS):
        if abs(target - yaw) < ANGLE * 0.5:
            break
        cmd, phase, power = turn(e, q, target - yaw, idle)
        nxt = heading(np.vstack((cmd, np.tile(q, (int(2.75 * HZ), 1)))))
        route.append({"from": yaw, "forecast": phase, "to": nxt, "power": float(power)})
        yaw = nxt
    return route
