"""Automatic choice of kinetic rank using only fitted motor coefficients."""

import numpy as np

from keel.fit import Evidence
from tare.recover import fit_factor

from .witness import local

CUTOFF = 8.0e-5


def initialize(A, B, o, legacy=False):
    g, d, h, k = local(A, B, o)
    e, V = np.linalg.eigh(g)
    if len(e) < 6 or e[-5] < 4.0e-6:
        raise ValueError("rank below five")
    if legacy and e[-6] < 4.0e-6:
        raise ValueError("weak")
    reduced = bool(e[-6] < CUTOFF and not legacy)
    if reduced:
        X = np.column_stack((np.zeros(len(o)), V[:, -5:] * np.sqrt(e[-5:])))
    else:
        X = V[:, -6:] * np.sqrt(e[-6:])
    f, r = fit_factor(X, e, d, k, o, h)
    model = Evidence(B, f, r)
    return model.solve(), reduced


def uncertainty(h, residual):
    v, J = h.diff(residual)
    noise = max(h.rms, h.model.noise)
    var = J @ h.L @ J.T
    return (
        np.linalg.norm(v[:3]) + noise * 3 * np.sqrt(var[:3, :3].trace()),
        np.linalg.norm(v[3:]) + noise * 3 * np.sqrt(var[3:, 3:].trace()),
    )


def plausible(h):
    f = h.f
    ev = np.linalg.eigvalsh(f.I)
    return bool(
        ev[0] > 1.0e-5
        and ev[2] < 1.18 * sum(ev[:2])
        and np.max(np.linalg.norm(f.W, axis=1)) < 1.8
    )
