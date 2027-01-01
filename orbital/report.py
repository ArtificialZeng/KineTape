"""Recompute the figures without rerunning MuJoCo."""

import json
from pathlib import Path
from statistics import median

import numpy as np
from scipy.stats import binomtest


def paired(a, b):
    w = sum(x and not y for x, y in zip(a, b, strict=True))
    l = sum(y and not x for x, y in zip(a, b, strict=True))
    return {"wins": w, "losses": l, "p": binomtest(w, w + l).pvalue if w + l else 1.0}


def summarize(rows, group):
    subset = [r for r in rows if r["group"] == group]
    valid = [r for r in subset if "probe" in r]
    p = [r["probe"] for r in valid]
    out = {
        "n": len(subset),
        "observed": len(valid),
        "tree": sum(v["tree"] for v in p),
        "holder": sum(r["probe"]["holder"] == r["holder"] for r in valid),
        "identified": sum(v["identified"] for v in p),
        "improved": sum(v["rms_mm"] < v["linear_mm"] for v in p),
        "below_mm": sum(v["rms_mm"] <= 1 for v in p),
        "peak_below_mm": sum(v["peak_mm"] <= 1 for v in p),
    }
    for k in [
        "fraction_error",
        "p_mm",
        "rms_mm",
        "linear_mm",
        "peak_mm",
        "size_mm",
        "slide_mm",
        "motion_mm",
    ]:
        out[k] = np.quantile([v[k] for v in p], [0.5, 0.9, 1.0]).tolist()
    out["third_axis_mm"] = median(v["spread_mm"][2] for v in p)
    if group == "loose":
        return out
    aimed = [r.get("aimed", {}).get("hit", False) for r in subset]
    for arm in ("aimed", "random", "direct"):
        z = [r[arm] for r in valid]
        success = [r.get(arm, {}).get("hit", False) for r in subset]
        hit = sum(success)
        ci = binomtest(hit, len(subset)).proportion_ci()
        first = [v["trace"][1]["error_mm"] for v in z if len(v["trace"]) > 1]
        out[arm] = {
            "hit": hit,
            "ci95": [ci.low, ci.high],
            "false": sum(v["state"] == "stop" and not v["hit"] for v in z),
            "plain_hit": sum(v["plain_hit"] for v in z),
            "plain_false": sum(
                v["first_plain"] is not None and not v["plain_hit"] for v in z
            ),
            "guard_vs_plain": paired(
                [v["hit"] for v in z], [v["plain_hit"] for v in z]
            ),
            "aimed_vs_arm": paired(aimed, success),
            "first_n": len(first),
            "first_error_mm": median(first),
            "post_mm": median(v["post_mm"] for v in z),
            "ticks": median(v["tick"] for v in z),
        }
    return out


def report(rows):
    return {group: summarize(rows, group) for group in ("tip", "tree", "loose")}


if __name__ == "__main__":
    print(
        json.dumps(
            report(json.loads(Path(__file__).with_name("scores.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
