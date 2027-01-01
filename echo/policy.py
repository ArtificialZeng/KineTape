"""One adaptive pickup stroke. Geometry comes from the change in inverse dynamics."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter1d

from crossdrive.graph import carry
from crossdrive.policy import accept, plan
from keel.fit import Evidence
from order.peel import peel
from plumb.infer import Jet
from plumb.policy import smooth
from tare.encoder import inputs
from tare.policy import execute
from tare.proprio import detect, gains
from tare.recover import fit_factor
from unfold.agent import ERRORS, Encounter, direct
from unfold.contest import Candidate
from unfold.fit import plausible
from unfold.task import Request

from .fit import design, incremental, refine
from .force import frame
from .match import pair, track, witness


def pickup(n, read, adaptive=True):
    a, u, t, _ = detect(n, read)
    raw = {"a": a, "u": u}
    if t is not None and t >= 1770:
        ref = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        bridge = read(ref)
        v = u[:1770].copy()
        b, v = track(a, v, read) if adaptive else (read(v), v)
        raw.update(bridge_ref=ref, bridge=bridge, b=b, v=v)
    return t, raw


def kinetic(data, gain):
    """For the transfer only. Suppress slow force terms before fitting the robot inertia."""
    X, y = inputs(data.b, data.v)

    def band(a):
        return gaussian_filter1d(a, 1.0, axis=0) - gaussian_filter1d(a, 5.0, axis=0)

    n = len(gain)
    coef = np.linalg.lstsq(band(X[:, 1:]), band(y) * gain, rcond=1e-8)[0]
    m = coef[2 * n : 3 * n]
    d = coef[3 * n : 3 * n + n * n].T.reshape((n, n, n))
    return Jet(
        np.zeros(n),
        np.zeros_like(m),
        0.5 * (m + m.T),
        0.5 * (d + d.swapaxes(0, 1)),
        None,
    )


def recover(raw, t, polynomial=False):
    data = pair(raw)
    q, v, a, y = witness(data, polynomial)
    X = design(q, v, a)
    n = q.shape[1]
    coeff = np.linalg.lstsq(
        gaussian_filter1d(X, 2.0, axis=0), gaussian_filter1d(y, 2.0, axis=0), rcond=1e-9
    )[0]
    M = coeff[1 + n : 1 + 2 * n].T
    k = gains(M)
    norm = M.diagonal() @ k
    if norm <= 1.0e-10:
        raise ValueError("no increment")
    k *= 0.5 / norm
    rec = (q, v, a, y * k)
    D = incremental(rec)
    ids = np.flatnonzero(D.mass.diagonal() > 0.00016)
    if len(ids) < 6:
        raise ValueError("too few carriers")
    o, _ = peel(abs(D.derivative), ids)
    B = kinetic(data, k)
    c = Encounter(
        None, B, k, o, raw["a"][t - np.array([0, 19, 38]), 0], raw["b"][-1, 0]
    )
    return c, D, tuple(x[:, o] for x in rec)


def initial(c, D):
    o = c.o
    ix = np.ix_(o, o)
    g, d = D.mass[ix], D.derivative[np.ix_(o, o, o)]
    h, k = D.static[o] / 9.81, D.stiffness[ix] / 9.81
    e, V = np.linalg.eigh(g)
    X = V[:, -6:] * np.sqrt(np.maximum(e[-6:], 0.0))
    return fit_factor(X, e, d, k, o, h)


@dataclass
class Estimate:
    f: object
    model: object
    C: np.ndarray
    L: np.ndarray
    x: np.ndarray
    rms: float

    def diff(self, fn):
        z = fn(self.f)
        dx = np.eye(len(self.x)) * 1.0e-6
        return z, (
            np.stack([fn(frame(self.x + s, self.f.order)) for s in dx], axis=1)
            - z[:, None]
        ) * 1.0e6


def solve(raw, t, delta, turn, polynomial=False):
    c, D, rec = recover(raw, t, polynomial)
    seed, r = initial(c, D)
    f, e, fit = refine(seed, rec)
    M = Evidence(c.B, f, r)
    # Ignore all static rows. Unknown position-dependent efforts corrupt those channels.
    n = len(c.o)
    rows = np.ones(len(M.obs), dtype=bool)
    offset = n * (n - 1) // 2
    rows[offset : offset + n + n * (n + 1) // 2] = False
    A = np.zeros((len(M.obs), n, 10))
    A[M.rows, M.labels] = M.base(f)
    U = A.reshape(len(M.obs), -1)[rows]
    C = np.linalg.solve(
        U.T @ U + np.diag(np.maximum(M.reg, 0.001) ** 2), U.T @ M.obs[rows]
    )
    L = np.linalg.inv(fit.jac.T @ fit.jac)
    M.noise = 0.0
    h = Estimate(f, M, C, L, fit.x, 2.5 * e)
    task = Request(c.approach, delta, turn)
    q, risk = direct(h, task)
    item = Candidate("echo", h, q, risk, plausible(h))
    return c, plan(c, item, delta, turn)


def perform(n, read, delta, turn):
    try:
        t, raw = pickup(n, read)
        if "b" not in raw:
            return {"status": "no model"}
        c, item = solve(raw, t, delta, turn)
        q, stop, last, data = carry(c, item, read)
        if not accept(item, q, stop, data):
            return {"status": "decline"}
        execute(n, read, last, q)
        return {
            "status": "sent",
            "path": c.o.tolist(),
            "q": q.tolist(),
            "pickup": t,
            "stops": stop.tolist(),
        }
    except ERRORS as exc:
        return {"status": "unknown", "error": str(exc)}
