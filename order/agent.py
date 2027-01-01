"""Public controller entry point. No simulator, seed, body file or evaluator."""

import numpy as np

from keel.design import verdict
from plumb.policy import smooth
from tare.goal import target
from tare.policy import execute
from tare.proprio import detect
from tare.sense import wave

from .policy import build, decide, decode, observe
from .reach import search


def classify(p):
    if verdict(p, p.estimate, p.q)["pass_gate"]:
        return "home", []
    f = p.estimate.f
    counts = search(f.W, f.P, *target(f, *p.goal), cap=1024)
    return ("visit" if counts[-1][1] else "excluded"), counts


def perform(ports, height, read):
    """Call read(T by ports references) to receive T by 2 by ports q and dq.

    Use only with the simulated servo contract in BOUNDARY.md. A return of
    'sent' means that the controller issued the transfer, not that it passed.
    """
    a, u, t, _ = detect(ports, read)
    note = {"event": t, "status": "no_pickup"}
    if t is None or t < 1770:
        return note
    read((1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0])
    v = wave(ports)[:1770]
    b = read(v)
    try:
        A, B, k = observe(a[:1770], b, u[:1770], v)
        o, info = decode(A, B)
        note.update(info, order=o.tolist(), relative_gains=(k[o] / k[o[0]]).tolist())
        p = build(A, B, k, o, (*a[t], height))
        first, counts = classify(p)
        note.update(decision=first, boxes=counts)
        if first == "excluded":
            return {**note, "status": "outside_fitted_reach"}
        q, last, details = decide(p, read, {})
        note.update(details)
    except (ValueError, np.linalg.LinAlgError, FloatingPointError) as e:
        return {**note, "status": "unknown", "error": str(e)}
    if not note["commit"]:
        return {**note, "status": "insufficient"}
    execute(ports, read, b[-1, 0] if last is None else last, q)
    return {**note, "status": "sent", "q": q.tolist()}
