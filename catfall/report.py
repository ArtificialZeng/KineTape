"""Summaries of all runs, including decisions that did not execute the task."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

from .policy import ANGLE, GUARD


def rows():
    return json.loads(Path(__file__).with_name("scores.json").read_text())


def stats(values):
    if not values:
        return None
    return dict(
        zip(
            ["median", "p95", "max"],
            np.quantile(values, [0.5, 0.95, 1]).tolist(),
            strict=True,
        )
    )


def summarize(group):
    done = [r for r in group if r["state"] == "go"]
    assert all("idle" in r and "null" in r for r in done)
    out = {
        "runs": len(group),
        "decisions": dict(Counter(r["state"] for r in group)),
        "committed": len(done),
        "survey_tracking_rms": stats([r["tracking"] for r in group]),
        "survey_peak_travel": stats([r["peak_survey"] for r in group]),
        "max_abs_momentum_residual": max(
            abs(v)
            for r in group
            for v in [r["survey_momentum"]]
            + [r[k]["momentum_residual"] for k in ("idle", "null") if k in r]
        ),
    }
    if not done:
        return out
    out.update(
        exact_tree_and_port=sum(r["structure"] for r in done),
        exact_sample=sum(r["event"] == r["history"][-1]["t"] for r in done),
        mass_max_relative_error=stats(
            [abs(np.array(r["estimated_mass"]) / r["mass"] - 1).max() for r in done]
        ),
        axis_max_error=stats(
            [
                np.linalg.norm(np.array(r["estimated_axes"]) - r["axes"], axis=1).max()
                for r in done
            ]
        ),
        commit_second=dict(Counter(r["history"][-1]["seconds"] for r in done)),
        straight_heading=sum(r["straight"] <= ANGLE for r in done),
        radius=stats([r["radius"] for r in done]),
    )
    for k in ("idle", "null"):
        trials = [r[k] for r in done]
        out[k] = {
            "passes": sum(t["pass"] for t in trials),
            "final_only": sum(t["final"] for t in trials),
            "over_5mm": sum(t["peak"] > GUARD for t in trials),
            "peak_mm": stats([1000 * t["peak"] for t in trials]),
            "angle_rad": stats([t["angle"] for t in trials]),
            "time_s": stats([t["seconds"] for t in trials]),
            "turns": stats([t["turns"] for t in trials]),
            "real_travel": stats([t["peak_port"] for t in trials]),
            "tip_mm": stats([1000 * r["radius"] * r[k]["error"] for r in done]),
            "phase_error_rad": stats(
                [
                    abs(a["from"] + a["forecast"] - a["to"])
                    for t in trials
                    for a in t["route"]
                ]
            ),
        }
    split = Counter((r["idle"]["pass"], r["null"]["pass"]) for r in done)
    wins, losses = split[True, False], split[False, True]
    out["paired"] = {
        "both": split[True, True],
        "idle_only": wins,
        "null_only": losses,
        "neither": split[False, False],
        "smaller_excursion_idle": sum(
            r["idle"]["peak"] < r["null"]["peak"] for r in done
        ),
        "two_sided_exact_p": binomtest(wins, wins + losses).pvalue
        if wins + losses
        else None,
        "equal_turns": sum(r["idle"]["turns"] == r["null"]["turns"] for r in done),
    }
    equal = [r for r in done if r["idle"]["turns"] == r["null"]["turns"]]
    out["equal_turn_scores"] = {
        k: sum(r[k]["pass"] for r in equal) for k in ("idle", "null")
    }
    return out


def summary(data):
    out = {
        g: summarize([r for r in data if r["group"] == g])
        for g in ["main", "noise", "drag", "shock"]
    }
    forcing = [r["idle"] for r in data if r["group"] == "drag" and r["state"] == "drag"]
    out["forced_drag"] = {
        "n": len(forcing),
        "would_pass": sum(x["pass"] for x in forcing),
        "heading_after_hold": sum(x["after_hold"] <= ANGLE for x in forcing),
        "absolute_drift_rad": stats([r["coast_change"] for r in forcing]),
    }
    return out


if __name__ == "__main__":
    print(json.dumps(summary(rows()), indent=2, allow_nan=False))
