"""Learn the free rotational dynamics without a reference mass or a support."""

import numpy as np

from pivot.body import fit as coarse
from pivot.body import improve, linear_order, neighbors
from pivot.geometry import eq

from .drives import fit_drives


def choose(raw):
    n = raw[0].shape[1]
    c, h, w, costs = coarse(raw)
    serial = list(linear_order(n, costs))
    seen = set()
    for P in [serial[0], *neighbors(costs, n, limit=8), *serial[1:]]:
        if tuple(P) in seen:
            continue
        seen.add(tuple(P))
        cc, hh, ww, err = improve(raw, P, c, h, w, iters=7)
        if err < 4.0e-6:
            return ((P, cc, hh, ww), err)


def metric_fit(model, raw, trace=0.22):
    P, c, _, _ = model
    n = len(P)
    A, O, b, _ = eq(model, raw, False)
    L = np.column_stack((A, O))
    if len(np.unique(P)) == n:
        # Serial. Fix the trace of the translation-reduced home rotational block.
        row = np.r_[np.tile([1.0, 0, 0, 1.0, 0, 1.0], n + 1), np.zeros(3 * n)]
        L = np.vstack((L, row))
        b = np.vstack((b, trace + 2 * c @ c))
    x, _, rank, _s = np.linalg.lstsq(L, b, rcond=1.0e-6)
    return np.r_[x[:, 0], 1.0, np.zeros(9)], rank


def fit(raw, command, trace=0.22):
    rec = choose(raw)
    if not rec:
        raise ValueError("no topology")
    model = rec[0]
    z, rank = metric_fit(model, raw, trace)
    d = fit_drives(model, z, raw, command)
    if not np.isfinite(d).all() or np.min(d[:, :4]) <= 0:
        raise ValueError("invalid drive fit")
    return model, z, d, rank
