"""Integrate ten disjoint calculations over a single first-contact table."""

import json
import sys
from pathlib import Path

import numpy as np

from .flow import bounds, shield
from .parts import (
    boxes,
    clock,
    law,
    moments,
    projection,
    refine,
    separator,
    state,
    window,
)
from .plant import DATA
from .regret import certificate, query_cost
from .separation import diameter, windows


def suite(H):
    e, d, _ = H.shape
    n = e + 1
    hits = clock.first_hit_histogram(H)
    volume, intervals = boxes.solve(H)
    r = np.random.default_rng(461751).integers(0, d, n).tolist()
    plans = []
    for J in [0, 1, 2, 3, 4]:
        p = projection.solve(H, r, J)
        if p is not None:
            plans.append(
                dict(
                    jitter=J,
                    changed=sum(a != b for a, b in zip(p, r)),
                    l1=sum(abs(a - b) for a, b in zip(p, r)),
                    plan=p,
                )
            )
        else:
            plans.append(dict(jitter=J, plan=None))

    def oracle(p):
        t = H[np.arange(e), p[:-1], p[1:]]
        bad = np.flatnonzero(t >= 0)
        if len(bad):
            return int(bad[np.argmin(t[bad])])
        return None

    plan, calls = refine.solve(
        n, d, lambda i, a: n * d * (a != r[i]) + abs(a - r[i]), oracle
    )
    background, alternatives = window.solve(H, 8)
    m = len(alternatives)
    return dict(
        predictive_widths=state.minimal_widths(H),
        first_contact=hits,
        safe_count=hits[-1],
        total=d**n,
        uniform_safe_fraction=hits[-1] / d**n,
        box_volume=volume,
        intervals=intervals,
        box_vs_all_safe=volume / hits[-1],
        target=r,
        projections=plans,
        first_failure_refinement=dict(oracle_calls=calls, plan=plan),
        isolated=dict(sites=m, background=background, alternate=alternatives),
        pair_moment_witness=moments.pair_bounds(16, "1/9", "7/135"),
        information=law.values(m, 2),
        no_hit_with_second_factorial=[
            separator.no_hit_bounds([1 / m] * m, b) for b in (0, m - 1)
        ],
        feedback_context_one_sided_by_depth=[
            min(n, t + 2) for t in [0, 1, 2, 4, 8, 16, 32, 64]
        ],
    )


def report():
    H = np.load(DATA / "plant.npz")["contact"]
    rows = json.loads((DATA / "witness.json").read_text())
    w = windows([r["plan"] for r in rows["low"]], 8)
    assert w == windows([r["plan"] for r in rows["high"]], 8)
    assert all(r["table"] == r["native"] for rr in rows.values() for r in rr)
    rarities = bounds(H, w)
    frontier = shield(H, w, 14)
    active = []
    for budget, (risk, forced) in enumerate(frontier):
        if active and risk == active[-1]["risk"]:
            continue
        lower, upper = bounds(H, w, forced)
        assert risk == upper
        active.append(dict(budget=budget, risk=risk, lower=lower, force=forced))
    return dict(
        width_diameter={k: diameter(H, k) for k in (2, 3, 4, 6, 8, 10, 16, 32, 63, 64)},
        data_risk=rarities,
        shield=active,
        regret=[certificate(H, k, b) for k, b in [(8, 2), (2, 4)]],
        interventions=query_cost(),
        products=suite(H),
    )


if __name__ == "__main__":
    Path(sys.argv[1]).write_text(json.dumps(report(), indent=2, default=str) + "\n")
