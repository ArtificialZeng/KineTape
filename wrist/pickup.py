"""Physical approach under PD, ending with a noisy estimate of the load offset."""

import numpy as np

from bough.live import Part, approach
from fingertip.bench import ERRORS, acquire
from fingertip.policy import neighbors, refine
from fulcrum.fit import Carrier
from fulcrum.motion import window
from glide.drive import DT
from glide.dynamics import regressor
from reach.flow import reach, segment
from sweep.weak import Windowed, difference
from tray.bench import SETTLE, Session
from tray.policy import locate, path


class FittedCarrier(Carrier):
    def update(self, q, u, xyz, goal, drop):
        original = super().update(q, u, xyz, goal, drop)
        b, law, _, info = original
        if law.rms <= 0.014:
            return original
        z = np.vstack([self.z, q[::40]])
        points = np.vstack([self.p, xyz])
        correction = []
        for order in list(neighbors(b))[1:]:
            candidate, err, _ = refine(b, z, points, order)
            if err > 60.0e-6:
                continue
            dyn = Windowed(candidate, q, u)
            if dyn.rms < min(0.014, law.rms / 3):
                correction.append(candidate)
        if len(correction) != 1:
            return original
        self.guesses = correction
        result = super().update(q, u, xyz, goal, drop)
        result[-1]["replaced"] = info
        return result


def pickup(b, seed, d, packet):
    a = Part(b, np.arange(b.n), np.zeros(b.n), 0.0)
    gen = np.random.default_rng(317 * seed)
    xyz = [a.raw()[a.target] + gen.uniform(-5.0e-5, 5.0e-5, 3)]
    start = a.positions[0]
    d["checks"] = []
    for j in range(56):
        end = reach(
            np.array(a.positions[::40]), np.array(xyz), b.goal, b.destination, j
        )
        acquire(a, xyz, gen, segment(start, end, a.ticks * DT, 0.08), 4)
        start = end
        if j + 1 not in (32, 44, 56):
            continue
        q, u, p = np.array(a.allq), np.array(a.allu), np.array(xyz)
        packet.update(reach_q=q, reach_u=u, reach_xyz=p)
        try:
            h = FittedCarrier(q[::40], p)
        except ERRORS:
            if j == 55:
                raise
            continue
        d["checks"].append([j + 1, h.history])
        if h.rms <= 60.0e-6:
            break
    # Discard every off-path parent assignment. Only the point path is visible.
    a = Part(b, h.vis, q[-1], a.ticks * DT)
    d["ports"] = h.vis
    # Return every unseen port to neutral during the visible carrier approach.
    rest = a.rest.copy()
    rest[a.ix] = 0.0

    def center(t):
        h = min(1.0, t / 0.24)
        return -rest * h**3 * (10 - 15 * h + 6 * h * h), -rest * 30 * h * h * (
            h - 1
        ) ** 2 / 0.24

    a.origin = 0
    a.aux = center
    body, law, p = approach(a, h, seed, d)
    packet.update(approach_q=np.array(a.allq), approach_u=np.array(a.allu), xyz=p)
    if not d["ready"]:
        raise ValueError("carrier fit rejected")
    q, u = np.array(a.positions), np.array(a.efforts)
    plan = path(body, a.n, law.theta, q[-1], b.goal, 0.9, v0=law.terminal(q, u))
    s = Session(a)
    s.execute(plan, len(plan.u) + SETTLE)
    d["pickup"] = b.error()
    Q, U = s.packet()
    packet.update(tare_q=Q, tare_u=U)
    Y = regressor(body, *difference(Q))
    w = np.sin(np.pi * (np.arange(len(Y)) + 0.5) / len(Y)) ** 4
    tare = (w / w.sum()) @ (U[1:] - Y @ law.theta)
    d["tare"] = tare
    packet["empty_q"], packet["empty_u"] = window(s)
    b.deposit()
    s.execute(plan, SETTLE, len(plan.u))
    Q, U = s.packet()
    packet.update(loaded_q=Q, loaded_u=U)
    first = locate(body, a.n, law.theta, Q, U - tare)
    d.update(estimate=first.mass, local=first.local)
    s.base = len(s.u)
    a.load_start = a.ticks
    a.aux = None
    a.rest = a.allq[-1].copy()
    d["off"] = np.flatnonzero(a.hide)
    b.start_readout()
    return s, law, first
