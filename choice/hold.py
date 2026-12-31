"""Prospective fixed-contact control comparison after observing delivery failures."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe
from carried.trial import M, geometry

from .plant import deliver, exchange
from .select import cost, load, triangles


def inertia(meta, ids):
    L = meta["L"]
    xy = geometry(L)[ids] - meta["com"]
    V = np.linalg.inv(np.column_stack([np.ones(3), xy]))
    moment = ((0.02 * L) ** 2 + 0.012**2) / 3
    modal = V.T @ np.diag([1, moment, moment]) @ V * meta["mass"]
    return float(M + np.linalg.eigvalsh(modal)[-1])


def run(seed):
    L = 12
    state, meta, old, truth, est, quality, sample = exchange(seed, L, 0)
    eligible = np.random.default_rng(seed * 83).random(L * L) < 0.45
    options = triangles(L, eligible, meta["com"], meta["mass"])
    plans, weights = options
    row = {
        "seed": seed,
        "L": L,
        "com": meta["com"],
        "mass": meta["mass"],
        "candidates": len(plans),
        "eligible": np.flatnonzero(eligible).tolist(),
        "exchange": quality,
        "results": {},
        "samples": sample.tolist(),
        "truth": truth.tolist(),
        "prior": old.diagonal().tolist(),
    }
    if not len(plans):
        return row
    score = cost(truth, options)
    best = cost(est, options).argmin()
    prior = cost(old.diagonal(), options).argmin()
    row.update(best_N=score.min(), best=plans[score.argmin()].tolist())
    good = safe(quality) and quality["matched"] and not quality["contaminated"]
    for name, idx, diag in [
        ("integrate", best, None),
        ("prior_delta", best, old.diagonal()),
        ("measured", best, est),
        ("prior_pick", prior, est),
    ]:
        reuse = name == "prior_pick" and best == prior
        outcome = (
            row["results"]["measured"]["delivery"]
            if reuse
            else deliver(state, meta, load(L * L, options, idx), diag)
        )
        ok = bool(good and safe(outcome) and all(outcome["matches"]))
        row["results"][name] = {
            "support": plans[idx].tolist(),
            "pressure": weights[idx].tolist(),
            "actual_N": score[idx],
            "regret_N": score[idx] - score.min(),
            "passed": ok,
            "delivery": outcome,
            "inertia_kg": inertia(meta, plans[idx]),
            "reuse": bool(reuse),
        }
    return row


def summary(rows):
    valid = [r for r in rows if r["candidates"]]
    stats = {"empty": [r["seed"] for r in rows if not r["candidates"]]}
    for name in ("integrate", "prior_delta", "measured", "prior_pick"):
        items = [r["results"][name] for r in valid]
        above = [x for x in items if x["inertia_kg"] > 42 * 28000 / 1.26e6]
        stats[name] = {
            "passed": sum(x["passed"] for x in items),
            "reused": sum(x["reuse"] for x in items),
            "failures": [r["seed"] for r in valid if not r["results"][name]["passed"]],
            "high_inertia": len(above),
            "high_inertia_failures": sum(not x["passed"] for x in above),
            "exact": int(sum(x["regret_N"] < 1e-9 for x in items)),
            "max_regret_N": max(x["regret_N"] for x in items),
            "mean_held_N": np.mean([x["delivery"]["held_N"] for x in items]),
            "mean_peak_N": np.mean([x["delivery"]["peak_command"] for x in items]),
            "median_height_mm": np.median([x["delivery"]["height_mm"] for x in items]),
            "max_height_mm": max(x["delivery"]["height_mm"] for x in items),
            "max_tilt_deg": max(x["delivery"]["tilt_deg"] for x in items),
            "max_abs_hold_error_N": max(
                abs(x["actual_N"] - x["delivery"]["held_N"]) for x in items
            ),
        }
    return stats


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    rows = []
    with ProcessPoolExecutor(4) as pool:
        for r in pool.map(run, range(76000, 76048)):
            rows.append(r)
            print(r["seed"], [t["passed"] for t in r["results"].values()], flush=True)
            (dest / "hold.json").write_text(
                json.dumps(rows, separators=(",", ":")) + "\n"
            )
    (dest / "hold_summary.json").write_text(json.dumps(summary(rows), indent=2) + "\n")
