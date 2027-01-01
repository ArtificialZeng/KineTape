"""Control from competing kinetic factors, using one optional commitment-free waypoint."""

from dataclasses import dataclass

import numpy as np

from keel.measure import measure
from tare.goal import ANGLE, TOL
from tare.policy import execute

from .agent import ERRORS, direct, pickup, prepare
from .fit import plausible
from .soft import adjust
from .task import Request, residual
from .witness import local, signal


@dataclass
class Candidate:
    key: str
    h: object
    q: np.ndarray
    risk: float
    physical: bool
    surprise: float = 0.0

    @property
    def accepted(self):
        return bool(self.physical and self.risk <= 1.0 and self.surprise <= 4.0)

    @property
    def score(self):
        return self.risk * (1.0 + 0.5 * self.surprise)

    def record(self):
        return {
            "key": self.key,
            "risk": self.risk,
            "physical": self.physical,
            "surprise": self.surprise,
            "accepted": self.accepted,
        }


def candidate(key, h, task, surprise=0.0):
    q, cost = direct(h, task)
    if not np.isfinite(cost):
        raise ValueError("invalid task uncertainty")
    return Candidate(key, h, q, cost, plausible(h), surprise)


def proposals(case, task):
    estimates = []
    try:
        policy, reduced = case.fit()
        estimates.append(candidate("five" if reduced else "six", policy, task))
        if reduced:
            try:
                estimates.append(candidate("signed", adjust(case, policy), task))
            except ERRORS:
                pass
    except ERRORS:
        pass
    if all(x.key != "six" for x in estimates):
        try:
            estimates.append(candidate("six", case.fit(legacy=True)[0], task))
        except ERRORS:
            pass
    return estimates


def prefer(estimates):
    if not estimates:
        return None
    return min(estimates, key=lambda x: (not x.accepted, not x.physical, x.score))


def agreed(estimates, task):
    best = prefer(estimates)
    if best is None or not best.accepted:
        return False
    for x in estimates:
        if not x.accepted or x is best:
            continue
        v = residual(x.h.f, best.q, task)
        if np.linalg.norm(v[:3]) > TOL or np.linalg.norm(v[3:]) > ANGLE:
            return False
    return True


def waypoint(case, estimates):
    best = prefer(estimates)
    goal = best.q[case.o]
    g, d, h, k = local(case.A, case.B, case.o)
    e = signal(g, d, h, k)[0]
    G = np.stack([goal, h])
    P = np.eye(len(h)) - np.linalg.pinv(G) @ G
    u = np.linalg.svd(e @ P, full_matrices=False)[2][0]
    subspace = np.linalg.eigh(P)[1][:, -4:].T
    options = np.vstack([u, subspace])
    radius = np.clip(0.6 * np.linalg.norm(goal), 0.09, 0.18)
    choices = goal * 0.5 + radius * np.vstack((options, -options)) @ P
    scores = []
    for q in choices:
        predictions = np.array([m.h.model.field(m.h.f, q) @ m.h.C for m in estimates])
        contrast = np.linalg.norm(predictions - predictions.mean(axis=0))
        scores.append(float(contrast + 0.1 * np.linalg.norm(e @ q)))
    return choices[int(np.argmax(scores))], scores


def update(case, task, estimates, ref, obs):
    proposals = []
    for item in estimates:
        try:
            h = item.h
            m = h.model
            pt = measure(obs, ref, case.gain, case.B, m)
            pred, J, V = h.predict(pt.q)
            err = pt.delta - pred
            S = V + J @ h.L @ J.T + np.diag(pt.std**2)
            shock = float(
                np.sqrt(err @ np.linalg.solve(S, err) / len(err)) / max(h.rms, m.noise)
            )
            if np.isfinite(shock):
                proposals.append(candidate(item.key, m.solve([pt]), task, shock))
        except ERRORS:
            pass
    return proposals


def choose(case, task, items, read):
    best = prefer(items)
    log = {"initial": [v.record() for v in items], "stop": "unavailable"}
    if best is None:
        return None, None, log
    if agreed(items, task):
        log["stop"] = "direct"
        return best, case.last, log
    d, scores = waypoint(case, items)
    ref, obs = case.move(d, read)
    updated = update(case, task, items, ref, obs)
    log.update(stop="visit", contrasts=scores, updated=[v.record() for v in updated])
    return prefer(updated), obs[-1, 0], log


def perform(ports, read, delta, turn):
    """Use the requested approach-relative translation and rotation, in meters and matrix form."""
    t, raw = pickup(ports, read)
    if "b" not in raw:
        return {"status": "no_pickup"}
    try:
        case = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
        task = Request(case.approach, delta, turn)
        result, anchor, log = choose(case, task, proposals(case, task), read)
    except ERRORS as exc:
        return {"status": "unknown", "error": str(exc)}
    log.update(path=case.o.tolist(), status="decline")
    if result is not None:
        log.update(model=result.key)
        if result.accepted:
            execute(ports, read, anchor, result.q)
            log.update(status="sent", q=result.q.tolist())
    return log
