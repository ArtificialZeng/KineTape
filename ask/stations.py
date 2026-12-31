"""Eight-station physical study. The lower bound is analytical."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .fixture import simulate
from .route import CENTERS, DELTA, TOL, M


def case(seed):
    k = seed - 79000
    if k < 2 * M:
        g = CENTERS[k // 2]
        x = np.full(M, DELTA)
        x[k // 2] = DELTA if k % 2 else -DELTA
        label = "witness"
    else:
        rng = np.random.default_rng(171 * seed)
        g = rng.uniform(CENTERS.min(), CENTERS.max())
        x = rng.uniform(-DELTA, DELTA, M)
        label = "continuous"
    return {"set": label, **simulate(g, x, seed)}


def summary(cases):
    result = {}
    for group in ["witness", "continuous", "combined"]:
        subset = [r for r in cases if group == "combined" or r["set"] == group]
        result[group] = {}
        for arm in ("route", "all"):
            rows = [r["arms"][arm] for r in subset]
            result[group][arm] = {
                "total": len(rows),
                "queries": sum(r["queries"] for r in rows),
                "one": sum(r["queries"] == 1 for r in rows),
                "passed": sum(r["passed"] for r in rows),
                "failed_seeds": [
                    r["seed"] for r in subset if not r["arms"][arm]["passed"]
                ],
                "certified": sum(r["certified"] for r in rows),
                "within": int(sum(r["excess_N"] <= TOL for r in rows)),
                "exact": int(sum(r["excess_N"] <= 1e-9 for r in rows)),
                "max_bound_N": max(r["bound_N"] for r in rows),
                "max_excess_N": max(r["excess_N"] for r in rows),
                "max_abs_read_error_N": max(r["worst_read_error_N"] for r in rows),
                "max_bound_violation_N": max(
                    [0.0] + [r["excess_N"] - r["bound_N"] for r in rows]
                ),
                "mean_positive_J": np.mean([r["exchange"]["positive_J"] for r in rows]),
                "mean_held_N": np.mean([r["delivery"]["held_N"] for r in rows]),
                "max_height_mm": max(r["delivery"]["height_mm"] for r in rows),
                "max_tilt_deg": max(r["delivery"]["tilt_deg"] for r in rows),
            }
    return result


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(case, range(79000, 79064)))
    (dest / "stations.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")
    (dest / "station_summary.json").write_text(
        json.dumps(summary(rows), indent=2) + "\n"
    )
