"""Post-hoc lower bounds without optimizing any controller.

Hypothesis being tested: one displacement works for EVERY permutation of a
given unordered set of true axes. This is separate from the frozen scores.
"""

import json

import numpy as np

from .score import load


def deficit(axes, beta, radius):
    lengths = np.linalg.norm(axes, axis=1)
    transverse = np.linalg.norm(axes[:, :2], axis=1) / lengths
    sine = np.sin(0.5 * beta) * transverse
    # Moving a factor from front to back conjugates the product by that factor.
    ratio = np.divide(
        np.sin(0.5 * radius), sine, out=np.ones_like(sine), where=sine > 0
    )
    caps = np.minimum(lengths, 2 * np.arcsin(np.clip(ratio, 0.0, 1.0)))
    # Drop all factors except one. The rest must cover distance to its subgroup.
    distances = 2 * np.arcsin(sine)
    shortfall = np.r_[beta, distances + caps] - radius - sum(caps)
    return float(max(shortfall))


def solve(axes, beta):
    if not (0 < beta < np.pi / 2 and np.all(np.linalg.norm(axes, axis=1) < np.pi)):
        raise ValueError("outside the short rotation regime")
    low, high = 0.0, beta
    for _ in range(48):
        mid = 0.5 * (low + high)
        if deficit(axes, beta, mid) > 1.0e-10:
            low = mid
        else:
            high = mid
    return low


def report(ds):
    rows = []
    for d in ds:
        lower = solve(np.array(d["axes"]), abs(d["turn"]))
        rows.append(
            {
                "seed": d["seed"],
                "lower": lower,
                "excluded": lower > 0.0300001,
                "parallel": d["parallel"],
            }
        )
    return {
        "n": len(rows),
        "spatial_excluded": sum(r["excluded"] and not r["parallel"] for r in rows),
        "parallel_excluded": sum(r["excluded"] and r["parallel"] for r in rows),
        "results": rows,
    }


if __name__ == "__main__":
    print(json.dumps(report(load()), indent=2))
