"""Paired changes. Branch only for distinct triangles."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe

from .plant import deliver, exchange
from .select import cost, load, triangles

ARMS = ("geometry", "prior", "one", "slope")


def pair(seed):
    L = 9 if seed < 75016 else 12
    n = L * L
    bodies = [exchange(seed, L, j) for j in (0, 1)]
    meta = bodies[0][1]
    eligible = np.random.default_rng(83 * seed).random(n) < 0.45
    opts = triangles(L, eligible, meta["com"], meta["mass"])
    plans, pressures = opts
    record = {
        "seed": seed,
        "L": L,
        "com": meta["com"],
        "mass": meta["mass"],
        "eligible": np.flatnonzero(eligible).tolist(),
        "candidates": len(plans),
        "worlds": [],
    }
    if not len(plans):
        return record
    scores = np.stack([cost(b[3], opts) for b in bodies])
    gap = scores - scores.min(axis=1, keepdims=True)
    record.update(
        shared_mean_floor_N=gap.mean(axis=0).min(),
        shared_max_floor_N=gap.max(axis=0).min(),
    )
    for j, (state, meta, old, truth, est, quality, sample) in enumerate(bodies):
        good = safe(quality) and quality["matched"] and not quality["contaminated"]
        xa, ya = sample[0]
        single = (old.sum(axis=1) - ya) / (1 - xa)
        models = {
            "geometry": np.zeros(n),
            "prior": old.diagonal(),
            "one": single,
            "slope": est,
        }
        results = {}
        seen = {}
        for name, d in models.items():
            values = cost(d, opts)
            i = int(values.argmin())
            if i in seen:
                outcome = results[seen[i]]["delivery"]
            else:
                outcome = deliver(state, meta, load(n, opts, i))
            ok = good and safe(outcome) and all(outcome["matches"])
            results[name] = {
                "support": plans[i].tolist(),
                "pressure": pressures[i].tolist(),
                "predicted_N": values[i],
                "actual_N": scores[j, i],
                "regret_N": gap[j, i],
                "delivery": outcome,
                "reuse": seen.get(i),
                "passed": bool(ok),
            }
            seen.setdefault(i, name)
        k = int(cost(bodies[1 - j][4], opts).argmin())
        record["worlds"].append(
            {
                "exchange": quality,
                "exchange_ok": bool(good),
                "best_N": scores[j].min(),
                "best": plans[scores[j].argmin()].tolist(),
                "swapped_regret_N": gap[j, k],
                "max_error_N_m": abs(est - truth).max(),
                "samples": sample.tolist(),
                "truth": truth.tolist(),
                "prior": old.diagonal().tolist(),
                "anchors_old": old.sum(axis=1).tolist(),
                "results": results,
            }
        )
    return record


def report(records, arms=ARMS):
    valid = [r for r in records if r["worlds"]]
    rows = [w for r in valid for w in r["worlds"]]

    def stats(x):
        a = np.asarray(x)
        return {
            "mean": a.mean(),
            "median": np.median(a),
            "max": a.max(),
            "min": a.min(),
        }

    out = {
        "pairs": len(records),
        "empty": [r["seed"] for r in records if not r["worlds"]],
        "candidates": stats([r["candidates"] for r in records]),
        "exchange": sum(r["exchange_ok"] for r in rows),
        "swapped_regret_N": stats([r["swapped_regret_N"] for r in rows]),
        "max_error_N_m": stats([r["max_error_N_m"] for r in rows]),
        "shared_mean_floor_N": stats([r["shared_mean_floor_N"] for r in valid]),
        "shared_max_floor_N": stats([r["shared_max_floor_N"] for r in valid]),
    }
    for name in arms:
        a = [w["results"][name] for w in rows]
        plans = [[w["results"][name]["support"] for w in r["worlds"]] for r in valid]
        out[name] = {
            "passed": sum(x["passed"] for x in a),
            "exact": sum(x["regret_N"] < 1e-9 for x in a),
            "near": sum(x["regret_N"] <= 0.1 for x in a),
            "reused": sum(x["reuse"] is not None for x in a),
            "switched": sum(p != q for p, q in plans),
            "regret_N": stats([x["regret_N"] for x in a]),
            "held_N": stats([x["delivery"]["held_N"] for x in a]),
            "delivery_peak_N": stats([x["delivery"]["peak_command"] for x in a]),
            "delivery_height_mm": stats([x["delivery"]["height_mm"] for x in a]),
            "held_mismatch_N": max(
                abs(x["actual_N"] - x["delivery"]["held_N"]) for x in a
            ),
        }
    out["beats_shared_mean_floor"] = sum(
        np.mean([w["results"]["slope"]["regret_N"] for w in r["worlds"]])
        < r["shared_mean_floor_N"] - 1e-9
        for r in valid
    )
    out["no_shared_near"] = sum(r["shared_max_floor_N"] > 0.1 for r in valid)
    return out


if __name__ == "__main__":
    destination = Path(sys.argv[1])
    destination.mkdir(exist_ok=True, parents=True)
    rows = []
    with ProcessPoolExecutor(4) as pool:
        for item in pool.map(pair, range(75000, 75032)):
            print(
                item["seed"],
                item["candidates"],
                [w["results"]["slope"]["passed"] for w in item["worlds"]],
                flush=True,
            )
            rows.append(item)
            (destination / "pairs.json").write_text(
                json.dumps(rows, separators=(",", ":")) + "\n"
            )
    (destination / "summary.json").write_text(
        json.dumps(report(rows), indent=2, default=int) + "\n"
    )
