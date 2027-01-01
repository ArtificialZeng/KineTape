"""Control through two motor channels. No simulator or body description."""

from dataclasses import dataclass

import numpy as np

from keel.measure import measure, reach
from order.policy import decode, observe
from plumb.policy import smooth
from tare.goal import ANGLE, TOL
from tare.policy import execute
from tare.proprio import detect
from tare.sense import wave

from .correction import plan
from .fit import initialize, plausible, uncertainty
from .task import command, residual
from .witness import local, steer

ERRORS = (ValueError, np.linalg.LinAlgError, FloatingPointError)


@dataclass
class Encounter:
    A: object
    B: object
    gain: np.ndarray
    o: np.ndarray
    approach: np.ndarray
    last: np.ndarray

    def opening(self, height, random=None):
        return steer(*local(self.A, self.B, self.o), height, random)

    def fit(self, legacy=False):
        return initialize(self.A, self.B, self.o, legacy)

    def move(self, d, read):
        step = np.zeros_like(self.last)
        step[self.o] = d
        ref = reach(np.zeros_like(step), step)
        return ref, read(ref)

    def update(self, h, ref, log):
        pt = measure(log, ref, self.gain, self.B, h.model)
        return h.model.solve([pt]), pt


def prepare(a, u, t, b, v):
    A, B, k = observe(a[:1770], b, u[:1770], v)
    o, _ = decode(A, B)
    return Encounter(A, B, k, o, a[t - np.array([0, 19, 38]), 0], b[-1, 0])


def pickup(n, read):
    a, u, t, _ = detect(n, read)
    raw = {"a": a, "u": u}
    if t is not None and t >= 1770:
        bridge_ref = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        bridge = read(bridge_ref)
        v = wave(n)[:1770]
        b = read(v)
        raw.update(bridge_ref=bridge_ref, bridge=bridge, b=b, v=v)
    return t, raw


def direct(h, task):
    q = command(h.f, task)
    p, a = uncertainty(h, lambda t: residual(t, q, task))
    return q, float(max(p / TOL, a / ANGLE))


def perform(n, height, read, receive):
    """Lift, receive a correction in the approach frame, decide and act.

    receive takes no arguments and returns (translation, rotation matrix).
    Only the motor callback read(ref) sees any controls.
    """
    t, x = pickup(n, read)
    if "b" not in x:
        return {"status": "no_pickup"}
    try:
        p = prepare(x["a"], x["u"], t, x["b"], x["v"])
        plans, _, _ = p.opening(height)
        ref, log = p.move(plans["open"], read)
        delta, turn = receive()
        h, reduced = p.fit()
        h, _ = p.update(h, ref, log)
        anchor = log[-1, 0]
        q, risk = plan(h, (anchor, p.approach, delta, turn))
    except ERRORS as error:
        return {"status": "unknown", "error": str(error)}
    note = {"path": p.o.tolist(), "reduced": reduced, "risk": risk, "status": "decline"}
    if plausible(h) and risk <= 1.0:
        execute(n, read, anchor, q)
        note.update(status="sent", q=q.tolist())
    return note
