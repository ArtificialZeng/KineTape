"""Exact lower/upper certificates for a finite control game, with no simulation."""

from fractions import Fraction as F
from math import comb

import numpy as np


def certificate(H, k, b):
    """One eligible delayed follower every k cars. All other cars brake immediately."""
    sites = list(range(1, len(H) + 1, k))
    m = len(sites)
    late = H.shape[1] - 1
    if k < 2 or b < 1 or m < b * (b + 2):
        raise ValueError("closed form requires m >= b*(b+2), k>=2")
    # Every subset, before or after cancellation, hits iff a delayed follower remains.
    if (H[:, 0, 0] >= 0).any() or (H[np.array(sites) - 1, 0, late] < 0).any():
        raise ValueError("isolated gate model not realized")
    if any(H[i, late, 0] >= 0 for i in sites if i < len(H)):
        raise ValueError("expected exactly one hazardous edge per active gate")
    p = F(1, b + 1)
    gap = F(b, b + 1) * (1 - F(b, m))
    # 1 - uniform rescue probability <= gap * (1 + size / b).
    coverage = [F(comb(b, t), comb(m, t)) for t in range(b + 1)]
    assert all(1 - c <= gap * (1 + F(t, b)) for t, c in enumerate(coverage))
    assert gap * (1 + F(b + 1, b)) >= 1
    return dict(
        k=k,
        sites=sites,
        m=m,
        overrides=b,
        priors=comb(m, b),
        activation=str(p),
        oracle_risk=str(p),
        deterministic_risk="1",
        randomized_risk=str(p + gap),
        deterministic_regret=str(1 - p),
        randomized_regret=str(gap),
        schedule_interventions=2**m,
    )


def query_cost(n=64, k=8):
    """Independent gates at odd vehicle IDs. No assumption of probabilistic independence."""
    sites = range(1, n, 2)
    # Every nonempty visible subset has a unique rightmost gate j. Earliest
    # gate i >= max(0,j-k+1). Any subset of the lower-index gates in this
    # span can precede j, with the constant monomial counted separately.
    visible = 1 + sum(1 << sum(j - k < i < j for i in sites) for j in sites)
    return dict(
        gates=len(sites),
        width=k,
        visible_rank=visible,
        missing_rank=2 ** len(sites) - visible,
    )
