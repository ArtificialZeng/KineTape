"""Summarize the committed rows without a physics engine."""

import json
from collections import Counter
from pathlib import Path

import numpy as np

from .policy import LIMIT


def rows():
    return json.loads(Path(__file__).with_name("scores.json").read_text())


def stats(values):
    if not values:
        return None
    return dict(
        zip(
            ["min", "median", "p95", "max"],
            np.quantile(values, [0, 0.5, 0.95, 1]).tolist(),
            strict=True,
        )
    )


def short(row):
    return next(
        (
            h["count"]
            for h in row["looks"]
            if h.get("bound", 1) * 0.35 <= LIMIT and h["peak"] * 0.35 <= 1
        ),
        None,
    )


def metrics(group):
    done = [r for r in group if "errors" in r]
    proposed = [
        next((h for h in r["looks"] if h.get("peak", 2) <= 1), None) for r in group
    ]
    plans = [h for h in proposed if h]
    end = [r["looks"][-1] for r in done]
    miss = [max(r["errors"]) for r in done]
    mass = [abs(np.array(r["estimated_mass"]) / r["mass"] - 1).max() for r in done]
    axes = [
        np.linalg.norm(np.array(r["estimated_axes"]) - r["axes"], axis=1).max()
        for r in done
    ]
    return {
        "n": len(group),
        "decisions": dict(Counter(r["looks"][-1]["state"] for r in group)),
        "accepted": len(done),
        "wrong_tree_or_tip": sum(not h["structure"] for h in end),
        "misses": sum(x > LIMIT for x in miss),
        "exceeded_bound": sum(x > h["bound"] for x, h in zip(miss, end, strict=True)),
        "max_error": stats(miss),
        "max_error_mm": stats([1000 * r["radius"] * max(r["errors"]) for r in done]),
        "bound": stats([h["bound"] for h in end]),
        "max_link_relative_error": stats(mass),
        "max_axis_error": stats(axes),
        "go_samples": dict(Counter(h["count"] for h in end)),
        "peak_position": max(r["peak"] for r in group),
        "noise_over_sd": stats([r["sigma"] / r["level"] for r in group]),
        "first_structure_plans": len(plans),
        "first_structure_misses": sum(h["error"] > LIMIT for h in plans),
        "first_structure_wrong_tree": sum(not h["structure"] for h in plans),
        "short_would_go": sum(bool(short(r)) for r in group),
        "short_earlier_on_go": sum(short(r) < r["looks"][-1]["count"] for r in done),
    }


def summary(data):
    regular = [r for r in data if r["n"] > 4 and r["sigma"] == 1e-4]
    stress = [r for r in data if r["sigma"] == 0.004]
    twins = [r for r in data if r["n"] == 4]
    successful = Counter(
        r["seed"] for r in twins if "errors" in r and max(r["errors"]) <= LIMIT
    )
    return {
        "regular": metrics(regular),
        "stress": metrics(stress),
        "twins": metrics(twins),
        "both": sum(x == 2 for x in successful.values()),
        "swapped": stats([r["exchanged"] for r in twins if "exchanged" in r]),
        "minimum_shared_floor": min(r["shared_floor"] for r in twins),
        "families": {
            f: metrics([r for r in regular if r["family"] == f])
            for f in ("random", "grid")
        },
    }


if __name__ == "__main__":
    print(json.dumps(summary(rows()), indent=2, allow_nan=False))
