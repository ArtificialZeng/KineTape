"""Follow-up summaries, distinct from the original frozen scores."""

import json
from collections import Counter
from pathlib import Path

import numpy as np

from .policy import LIMIT
from .report import stats


def rows():
    return json.loads(Path(__file__).with_name("refit.json").read_text())


def metrics(group):
    pair = [r for r in group if "plain" in r and "variance" in r]
    done = [r for r in group if "error" in r]
    return {
        "n": len(group),
        "decisions": dict(Counter(r["state"] for r in group)),
        "accepted": len(done),
        "misses": sum(r["error"] > LIMIT for r in done),
        "wrong_tree_or_tip": sum(not r["structure"] for r in done),
        "risk_underestimates": sum(r["error"] > r[r["state"]]["risk"] for r in done),
        "max_error": stats([r["error"] for r in done]),
        "max_error_mm": stats([1000 * r["radius"] * r["error"] for r in done]),
        "max_link_relative_error": stats(
            [abs(np.array(r["estimated_mass"]) / r["mass"] - 1).max() for r in done]
        ),
        "max_axis_error": stats(
            [
                np.linalg.norm(np.array(r["estimated_axes"]) - r["axes"], axis=1).max()
                for r in done
            ]
        ),
        "original_authorized": sum(r["original"] for r in group),
        "both_plans": len(pair),
        "variance_better": sum(
            r["variance"]["error"] < r["plain"]["error"] for r in pair
        ),
        "paired_plain": stats([r["plain"]["error"] for r in pair]),
        "paired_variance": stats([r["variance"]["error"] for r in pair]),
        "noise_over_sd": stats([r["sigma"] / r["level"] for r in group]),
    }


def summary(data):
    return {
        k: metrics(g)
        for k, g in [
            ("retrospective", [r for r in data if r["retrospective"]]),
            (
                "fresh",
                [r for r in data if not r["retrospective"] and r["sigma"] == 0.004],
            ),
            ("harder", [r for r in data if r["sigma"] == 0.012]),
        ]
    }


if __name__ == "__main__":
    print(json.dumps(summary(rows()), indent=2, allow_nan=False))
