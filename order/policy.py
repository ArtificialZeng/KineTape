"""Reuse the Keel estimator, replacing only the inferred carrier order."""

import numpy as np

from keel.design import Pickup, proposal, verdict, visit
from keel.fit import Evidence
from tare.coeff import fit
from tare.goal import command
from tare.proprio import gains, prepare, proxy
from tare.recover import fit_pose

from .peel import bounds, peel


def observe(a, b, u, v):
    M = prepare(a, b, u, v)
    k = gains(*M)
    trace = np.diag(M[1] - M[0]) @ k
    if trace <= 1e-12:
        raise ValueError("no inertial increment")
    k *= 0.5 / trace
    return fit(proxy(a, u, k)), fit(proxy(b, v, k)), k


def decode(A, B):
    ids = np.flatnonzero(np.diag(B.mass - A.mass) > 0.00012)
    if len(ids) < 2:
        raise ValueError("too few ports")
    D = np.maximum(abs(A.derivative), abs(B.derivative))
    o, record = peel(D, ids)
    # A slide has constant self-inertia and a height linear in its travel.
    K = np.maximum(abs(A.stiffness), abs(B.stiffness))
    slides = (K.diagonal() < 0.20) & (D.diagonal(axis1=0, axis2=1).max(axis=0) < 0.006)
    load = B.static - A.static
    valid = slides & (abs(load) > 0.005)
    weights = np.divide(A.static, load, where=valid, out=np.zeros_like(load))
    result = o.copy()
    for j in range(1, len(o)):
        while j > 0:
            a, b = result[j - 1 : j + 1]
            if not (valid[a] and valid[b] and weights[b] > weights[a] > 0):
                break
            result[j - 1 : j + 1] = [b, a]
            j -= 1
    return result, {
        "peel": o.tolist(),
        "bounds": bounds(record),
        "slides": ids[slides[ids]].tolist(),
        "weights": {str(j): float(weights[j]) for j in ids if valid[j]},
    }


def build(A, B, k, o, goal):
    ix = np.ix_(o, o)
    f, r = fit_pose(
        (B.mass - A.mass)[ix],
        (B.derivative - A.derivative)[np.ix_(o, o, o)],
        ((B.stiffness - A.stiffness) / 9.81)[ix],
        o,
        (B.static - A.static)[o] / 9.81,
    )
    model = Evidence(B, f, r)
    h = model.solve()
    q = command(h.f, *goal)
    return Pickup(model, h, f, None, k, B, goal, command(f, *goal), q)


def decide(p, read, raw):
    gate = verdict(p, p.estimate, p.q)
    row = {"gate": gate, "stop": "home", "commit": gate["pass_gate"]}
    raw.update(
        reference=p.q,
        W=p.estimate.f.W,
        P=p.estimate.f.P,
        up=p.estimate.f.up,
        inertia=p.estimate.f.I,
        mass=p.estimate.f.mass,
    )
    if row["commit"]:
        return p.q, None, row
    choices, risk = proposal(p)
    best = int(np.argmin(risk))
    q, _h, end, ref, log, pt, expected, surprise = visit(p, choices[best], read)
    raw.update(
        intermediate_ref=ref,
        intermediate_obs=log,
        prediction=expected,
        delta=pt.delta,
        center=pt.q,
    )
    row.update(
        stop="measure",
        index=best,
        updated=end,
        surprise=surprise,
        forecast=float(
            np.linalg.norm(expected - pt.delta) / max(1e-12, np.linalg.norm(pt.delta))
        ),
        commit=bool(end["pass_gate"] and surprise <= 4.0),
    )
    return q, log[-1, 0], row
