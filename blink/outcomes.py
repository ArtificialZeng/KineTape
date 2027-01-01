"""Evaluate task-conditioned sensing on the held-out bodies and separate reuse."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest


def describe(rows, kind):
    a = [r[kind] for r in rows]
    runs = [r["choose"] for r in a if "covered" in r["choose"]]
    ambiguous = [v for v in runs if len(v["log"]["families"][-1]) > 1]
    result = {
        "n": len(a),
        "before": sum(v["passed"] for v in a),
        "interrupted_four": sum(v["midpulse"] == 4 for v in a),
        "probed": len(runs),
        "covered": sum(v["covered"] for v in runs),
        "selected_live": sum(v["valid_pair"] for v in runs),
        "uncertain": len(ambiguous),
        "uncertain_hits": sum(v["success"] for v in ambiguous),
        "one_packet": sum(len(v["log"]["families"]) == 1 for v in runs),
    }
    for name in ("choose", "repeat"):
        z = [t[name] for t in a]
        result[name] = {"success": sum(t["success"] for t in z)}
        for k in ("added", "degrees", "reads", "closure", "rate"):
            result[name][k] = np.quantile([t[k] for t in z], [0, 0.5, 0.9, 1]).tolist()
    return result


def summarize(rows):
    new = [r for r in rows if "partial" in r]
    reuse = [r for r in rows if "partial" not in r]
    names = ["irregular", "partial"]
    a, b = [
        np.array([all(z[k][method]["success"] for k in names) for z in new])
        for method in ("choose", "repeat")
    ]
    w, l = int((a & ~b).sum()), int((b & ~a).sum())
    ci = binomtest(int(a.sum()), len(new)).proportion_ci()
    result = {
        "n": len(new),
        "choose": int(a.sum()),
        "repeat": int(b.sum()),
        "low": ci.low,
        "high": ci.high,
        "wins": w,
        "losses": l,
        "p": binomtest(w, w + l).pvalue if w + l else 1.0,
    }
    result.update({k: describe(new, k) for k in names})
    result["reuse"] = describe(reuse, "irregular")
    return result


if __name__ == "__main__":
    print(
        json.dumps(
            summarize(
                json.loads(Path(__file__).with_name("selection.json").read_text())
            ),
            indent=2,
        )
    )
