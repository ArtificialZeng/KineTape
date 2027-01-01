"""Reduce the original per-body table. No inference, solver or simulator required."""

import json
from collections import Counter
from pathlib import Path
from statistics import median


def model_pass(g):
    return bool(g and max(g["point_mm"]) <= 1 and max(g["angle_deg"]) <= 0.5)


def geometry(records, key):
    pairs = [(r, r["geometry"][key]) for r in records if r["geometry"][key]]
    if not pairs:
        return {"available": 0}
    errors = [g for _, g in pairs]
    carriers = [g for r, g in pairs if r["support"]]
    return {
        "available": len(errors),
        "all_12": sum(map(model_pass, errors)),
        "poses_pass": sum(
            p <= 1 and w <= 0.5
            for g in errors
            for p, w in zip(g["point_mm"], g["angle_deg"], strict=True)
        ),
        "median_mm": median(p for g in errors for p in g["point_mm"]),
        "median_deg": median(w for g in errors for w in g["angle_deg"]),
        "median_mass_pct": median(
            100 * abs(g["mass"] / r["mass"] - 1) for r, g in pairs
        ),
        "median_I_pct": median(100 * g["relative_I"] for g in errors),
        "correct_types_on_correct_sets": sum(g["correct_kinds"] for g in carriers),
        "types_on_correct_sets": sum(len(g["kinds"]) for g in carriers),
    }


def actions(rows):
    return {
        key: sum(r["actions"].get(key, {}).get("success", False) for r in rows)
        for key in ["gravity", "first", "bend", "proposed"]
    }


def summary(records):
    chosen = [r for r in records if r["commit"]]
    refused = [r for r in records if not r["commit"]]
    models = {k: geometry(records, k) for k in ("projected", "raw", "cold")}
    return {
        "bodies": len(records),
        "support": sum(r["support"] for r in records),
        "exact_parent": sum(r["exact"] for r in records),
        "slide_only_or_exact": sum(r["equiv"] for r in records),
        "commits": len(chosen),
        "early": sum(len(r["history"]) == 2 for r in chosen),
        "passed": sum(r["passed"] for r in records),
        "false_commits": [r["seed"] for r in chosen if not r["passed"]],
        "declines": dict(Counter(r["history"][-1]["decision"] for r in refused)),
        "forced_on_declines": actions(refused)["proposed"],
        "forced_on_all": actions(records),
        "same_commits": actions(chosen),
        "models": models,
        "delivered_with_all_12": sum(
            r["passed"] and model_pass(r["geometry"]["projected"]) for r in records
        ),
        "held_median_mm": median(r["actions"]["proposed"]["mm"] for r in chosen)
        if chosen
        else None,
        "held_median_deg": median(r["actions"]["proposed"]["deg"] for r in chosen)
        if chosen
        else None,
        "by_axes_n_commit_deliver_forecast": {
            str(m): [
                len(t),
                sum(x["commit"] for x in t),
                sum(x["passed"] for x in t),
                sum(model_pass(x["geometry"]["projected"]) for x in t),
            ]
            for m in range(6, 11)
            for t in [[x for x in records if len(x["path"]) == m]]
        },
    }


def report(rows):
    return {
        k: summary([r for r in rows if r["group"] == k]) for k in ("standard", "stress")
    }


if __name__ == "__main__":
    table = json.loads(Path(__file__).with_name("scores.json").read_text())
    print(json.dumps(report(table), indent=2, allow_nan=False))
