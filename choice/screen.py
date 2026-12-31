"""Restrict choices by a rigid-contact mass bound before scoring them."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe
from carried.trial import M, geometry

from .batch import report
from .plant import deliver, exchange
from .select import cost, load, triangles

LIMIT_KG = 42 * 28000 / 1.26e6
METHODS = ("unscreened", "prior", "one", "slope", "integrate")


def masses(meta, ids):
    L = meta["L"]
    xy = geometry(L)[ids] - meta["com"]
    V = np.linalg.inv(np.concatenate((np.ones((*ids.shape, 1)), xy), axis=2))
    moment = ((0.02 * L) ** 2 + 0.012**2) / 3
    inertia = V.transpose(0, 2, 1) @ np.diag([1, moment, moment]) @ V * meta["mass"]
    return M + np.linalg.eigvalsh(inertia)[:, -1]


def pair(seed):
    L = 12
    n = L * L
    bodies = [exchange(seed, L, j) for j in (0, 1)]
    meta = bodies[0][1]
    eligible = np.random.default_rng(83 * seed).random(n) < 0.45
    opts = triangles(L, eligible, meta["com"], meta["mass"])
    plans, pres = opts
    mu = masses(meta, plans)
    keep = mu < LIMIT_KG
    row = {
        "seed": seed,
        "L": L,
        "com": meta["com"],
        "mass": meta["mass"],
        "eligible": np.flatnonzero(eligible).tolist(),
        "before": len(plans),
        "candidates": int(keep.sum()),
        "worlds": [],
    }
    if not keep.any():
        return row
    scores = np.stack([cost(b[3], opts) for b in bodies])
    gap = scores[:, keep] - scores[:, keep].min(axis=1, keepdims=True)
    row.update(
        shared_mean_floor_N=gap.mean(axis=0).min(),
        shared_max_floor_N=gap.max(axis=0).min(),
    )

    def pick(diag):
        return int(np.where(keep, cost(diag, opts), np.inf).argmin())

    for j, (state, meta, old, truth, est, quality, sample) in enumerate(bodies):
        good = safe(quality) and quality["matched"] and not quality["contaminated"]
        xa, ya = sample[0]
        single = (old.sum(axis=1) - ya) / (1 - xa)
        best = pick(truth)
        measured = pick(est)
        results = {}
        seen = {}
        for name, i in zip(
            METHODS,
            [
                int(cost(est, opts).argmin()),
                pick(old.diagonal()),
                pick(single),
                measured,
                measured,
            ],
            strict=True,
        ):
            key = (name == "integrate", i)
            diag = None if key[0] else old.diagonal()
            if key in seen:
                outcome = results[seen[key]]["delivery"]
            else:
                outcome = deliver(state, meta, load(n, opts, i), diag)
            passed = good and safe(outcome) and all(outcome["matches"])
            ref = scores[j].min() if name == "unscreened" else scores[j, best]
            results[name] = {
                "support": plans[i].tolist(),
                "pressure": pres[i].tolist(),
                "inertia_kg": mu[i],
                "actual_N": scores[j, i],
                "regret_N": scores[j, i] - ref,
                "delivery": outcome,
                "reuse": seen.get(key),
                "passed": bool(passed),
            }
            seen.setdefault(key, name)
        row["worlds"].append(
            {
                "exchange": quality,
                "exchange_ok": bool(good),
                "best": plans[best].tolist(),
                "best_N": scores[j, best],
                "constraint_cost_N": scores[j, best] - scores[j].min(),
                "swapped_regret_N": scores[j, pick(bodies[1 - j][4])] - scores[j, best],
                "max_error_N_m": abs(est - truth).max(),
                "truth": truth.tolist(),
                "prior": old.diagonal().tolist(),
                "anchors_old": old.sum(axis=1).tolist(),
                "samples": sample.tolist(),
                "results": results,
            }
        )
    return row


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(4) as pool:
        for r in pool.map(pair, range(77000, 77032)):
            rows.append(r)
            print(
                r["seed"],
                r["candidates"],
                [w["results"]["slope"]["passed"] for w in r["worlds"]],
                flush=True,
            )
            (dest / "screen.json").write_text(
                json.dumps(rows, separators=(",", ":")) + "\n"
            )
    result = report(rows, METHODS)
    result["mean_constraint_cost_N"] = np.mean(
        [w["constraint_cost_N"] for r in rows for w in r["worlds"]]
    )
    (dest / "screen_summary.json").write_text(
        json.dumps(result, indent=2, default=int) + "\n"
    )
