"""Decide which physical quantity is missing before spending one sensor choice."""

from dataclasses import dataclass, field

import numpy as np

from beam.gate import interval, observe, risk
from beam.plan import sweep
from beam.policy import FRACTION
from catfall.motion import HZ
from cove.identify import empty, reroot
from cove.motion import survey
from keystone.chord import tail
from keystone.policy import run
from spindle.policy import Wait

from .contact import contact
from .fit import estimate


@dataclass
class History:
    root: object
    contact: tuple
    obs: np.ndarray
    cmds: np.ndarray
    acc: np.ndarray
    weight: float
    burst: object = None
    axis: complex = 0j
    pulses: list = field(default_factory=list)
    model: object = None
    ratio: float | None = None
    moves: list = field(default_factory=list)


def revise(hist, blocks):
    x = np.vstack([hist.obs] + blocks)
    u = np.vstack([hist.cmds] + hist.moves)
    k = estimate(hist.root, x, u, hist.acc, hist.contact, hist.weight, hist.burst)
    h = k.body.h
    if hist.pulses:
        h = sum(interval(k, hist.axis, hist.pulses)) / 2
    if h is not None and not 1 < h < 8:
        raise Wait("ratio")
    return k, h


def infer(n, read, move, log):
    # Acceleration ends before the earliest possible capture.
    commands = survey(n)
    x, acc = read(commands[: 4 * HZ])
    e = empty(x, acc, commands[: 4 * HZ])
    sigma = np.median(abs(np.diff(x[:80], n=4, axis=0))) / (0.67449 * np.sqrt(70))
    weight = float(np.sqrt(np.clip(sigma / 1e-5, 1, 10)))
    prev = None
    log["attempts"] = []
    for end in (7.5, 8.0, 9.0, 10.0):
        t = int(end * HZ)
        x = np.vstack([x, move(commands[len(x) : t])])
        step = {"sec": end}
        log["attempts"].append(step)
        try:
            c = contact(e, x, commands[:t])
        except Wait as ex:
            step["stop"] = str(ex)
            prev = None
            continue
        event, tip, _path, *_ = c
        step.update(tip=tip, event=event)
        if prev is not None and prev[1] == tip and abs(prev[0] - event) <= 2:
            step["stop"] = "stable"
            break
        prev = c
        step["stop"] = "repeat"
    else:
        raise Wait("unstable")
    parent, site = reroot(e.parent, tip)
    log.update(
        site=site,
        event=event,
        parent=parent.tolist(),
        delay=c[6].tolist(),
        decision=t,
    )
    return History(e, c, x, commands[:t], acc, weight)


def discover(n, read, move, log):
    hist = infer(n, read, move, log)
    e, path = hist.root, hist.contact[2]
    choice = (
        "switch"
        if path.all()
        else ("burst" if e.alpha is None and not path.any() else "none")
    )
    log["choice"] = choice
    return hist


def commit(hist, goal, read, move, detect, log):
    n = hist.cmds.shape[1]
    if log["choice"] == "burst":
        t = len(hist.obs)
        u = survey(n)[t : t + HZ]
        x, a = read(u)
        hist.burst = x, a[2:]
        hist.obs = np.vstack([hist.obs, x])
        hist.cmds = np.vstack([hist.cmds, u])
    k, h = revise(hist, [])
    if log["choice"] == "switch":
        scan = sweep(k, goal)
        samples = []

        def advance(u):
            x = move(u)
            samples.append((x, u))
            return x, None

        _, pulses = observe(
            k, scan, abs(goal), 0.001 * FRACTION, False, advance, detect, log
        )
        hist.axis, hist.pulses = scan.axis, pulses
        hist.obs = np.vstack([hist.obs] + [p[0] for p in samples])
        hist.cmds = np.vstack([hist.cmds] + [p[1] for p in samples])
        k, h = revise(hist, [])
        lo, hi = interval(k, hist.axis, pulses)
        log.update(lo=lo, hi=hi)
        if risk(lo, hi, abs(goal)) > 0.001:
            raise Wait("width")
    if h is None:
        raise Wait("ratio")
    hist.model, hist.ratio = k, h
    log["h"] = float(h)


def common(a, b):
    """Closest point to zero on the line segment from a to b."""
    d = b - a
    if not d:
        return a
    return a + np.clip(-(d.conjugate() * a).real / abs(d) ** 2, 0.0, 1.0) * d


def act(n, goal, turn, read, move, detect, log, compare=None):
    hist = discover(n, read, move, log)
    commit(hist, goal, read, move, detect, log)
    log["commit"] = len(hist.obs)

    def follow(u):
        hist.moves.append(u)
        return move(u)

    def choose(prior, miss, gap, item, k, h, q, yaw):
        p = common(prior, miss)
        item["consensus"] = [float(p.real), float(p.imag)]
        if compare is not None:
            delta = -p / (np.exp(1j * yaw) * k.body.delta * h)
            cmd, kind = tail(k.law, q, delta, gap, "chord")
            item["alt_kind"] = kind
            compare(q, cmd)
        return miss

    return run(hist, goal, turn, follow, "chord", log, revise=revise, decide=choose)
