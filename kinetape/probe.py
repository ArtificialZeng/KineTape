"""Design one scalar observation per slot and decode bounded count errors.

The optimizer accepts arbitrary *simulated* outcome columns. No assumption
of a linear superposition of single-fault responses is made.
"""

from __future__ import annotations

from dataclasses import dataclass
from operator import index

import numpy as np


@dataclass(frozen=True)
class Design:
    columns: tuple[int, ...]
    distance: int
    active_pairs: int


def decode(table, readings, distance):
    """Return a certified row index or None. Use None for known erasures.

    The caller must supply a verified lower bound on minimum Hamming distance.
    A row is accepted only for 2*substitutions + erasures < distance.
    Out-of-model events can coincide with a valid row.
    """
    a = np.asarray(table)
    if a.ndim != 2 or not len(a) or len(readings) != a.shape[1]:
        raise ValueError("expected a row per hypothesis and one reading per slot")
    if not 1 <= index(distance) <= a.shape[1]:
        raise ValueError("invalid distance")
    observed = [j for j, value in enumerate(readings) if value is not None]
    erased = a.shape[1] - len(observed)
    d = (a[:, observed] != [index(readings[j]) for j in observed]).sum(axis=1)
    winners = np.flatnonzero(2 * d + erased < distance)
    return int(winners[0]) if len(winners) == 1 else None


def design(table, slots, margins, *, batch=350):
    """Maximize minimum distance over a finite library, using constraint generation.

    table[h,j] is a candidate count for hypothesis h, slots[j] its slot
    (numbered from 0), margins[j] its minimum speed margin. The second
    objective prefers larger total margin to resolve ties. SciPy is optional
    at runtime and required for this design step.
    """
    from scipy.optimize import Bounds, LinearConstraint, milp
    from scipy.sparse import csc_matrix
    from scipy.spatial.distance import pdist

    a, g, m = np.asarray(table), np.asarray(slots), np.asarray(margins, dtype=float)
    if (
        a.ndim != 2
        or len(a) < 2
        or g.shape != (a.shape[1],)
        or not g.size
        or g.shape != m.shape
    ):
        raise ValueError("incompatible candidate library")
    if (
        g.dtype.kind not in "iu"
        or not np.isfinite(m).all()
        or np.any(m < 0)
        or not np.isfinite(a).all()
        or index(batch) < 1
    ):
        raise ValueError("invalid columns, margins or batch")
    n = len(np.unique(g))
    groups = (g[None, :] == np.arange(n)[:, None]).astype(float)
    if not np.all(groups.sum(1)):
        raise ValueError("missing slot")
    i, j = np.triu_indices(len(a), 1)
    chosen = np.argmax(np.where(groups, m, -1), axis=1)
    pairs = set()
    upper = n
    while True:
        d = np.rint(pdist(a[:, chosen], "hamming") * n).astype(int)
        if d.min() >= upper:
            return Design(tuple(map(int, chosen)), int(d.min()), len(pairs))
        pairs.update(np.argsort(d, kind="stable")[:batch])
        q = np.array(sorted(pairs))
        separates = (a[i[q]] != a[j[q]]).astype(float)
        upper = min(upper, int(((separates @ groups.T) > 0).sum(axis=1).min()))
        if d.min() == upper:
            return Design(tuple(map(int, chosen)), upper, len(pairs))
        mat = np.vstack(
            [np.c_[groups, np.zeros(n)], np.c_[separates, -np.ones(len(q))]]
        )
        rhs = np.r_[np.ones(n), np.zeros(len(q))]
        ub = np.r_[np.ones(n), np.full(len(q), np.inf)]
        # Secondary objective contributes strictly less than one unit of distance.
        coeff = np.r_[-m / max(50.0, 1 + n * m.max()), -1]
        solution = milp(
            coeff,
            integrality=1,
            bounds=Bounds(0, np.r_[np.ones(len(g)), upper]),
            constraints=LinearConstraint(csc_matrix(mat), rhs, ub),
            options={"mip_rel_gap": 0.0},
        )
        if not solution.success:
            raise RuntimeError(solution.message)
        upper = int(round(solution.x[-1]))
        chosen = np.array(
            [
                np.flatnonzero((solution.x[:-1] > 0.5) & (group > 0)).item()
                for group in groups
            ]
        )
