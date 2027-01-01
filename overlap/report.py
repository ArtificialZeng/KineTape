"""Joint statistics without treating matched worlds as independent draws."""

import json
from collections import Counter
from pathlib import Path

from scipy.stats import binomtest

from prism.report import groups, stats

BASE = Path(__file__).parent


def rows():
    return json.loads((BASE / "scores.json").read_text())


def study(data):
    u = [r["active"] for r in data]
    trial = groups(data)
    n = sum(all(r["active"]["success"] for r in q) for q in trial)
    stable = [r for r in data if "decision" in r["active"]]
    cols = {}
    for key in ["active", "quiet"]:
        w = [r[key] for r in data if key in r and r["active"].get("need")]
        cols[key] = {
            "attempt": len(w),
            "decoded": sum("miss" in s for s in w),
            "within": sum(s.get("miss", 1) <= 0.001 for s in w),
            "mm": stats([s["miss"] for s in w if "miss" in s], 1000),
            "sealed_decoded": sum("sealed_miss" in s for s in w),
            "sealed_within": sum(s.get("sealed_miss", 1) <= 0.001 for s in w),
            "sealed_mm": stats(
                [s["sealed_miss"] for s in w if "sealed_miss" in s], 1000
            ),
            "leaks": sum(s.get("retained", 1) < 0.85 for s in w),
            "retention_error": stats(
                [
                    s["retention_error"]
                    for s in w
                    if s.get("retention_error") is not None
                ]
            ),
            "tube_fail": sum(
                s.get("tube" if key == "quiet" else "probe_tube", 0) > 0.02 for s in w
            ),
        }

    def vals(key, mul=1):
        return stats([s[key] for s in u if key in s], mul)

    return {
        "runs": len(u),
        "all": n,
        "draws": len(trial),
        "ci": list(binomtest(n, len(trial)).proportion_ci()),
        "outcomes": Counter(s["reason"] for s in u),
        "overlap": sum(s.get("need", False) for s in u),
        "stable": len(stable),
        "tree_site": sum(
            r["active"]["parent"] == r["parent_ref"]
            and r["active"]["site"] == r["site_ref"]
            for r in stable
        ),
        "event": sum(r["active"]["event"] == r["event_ref"] for r in stable),
        "gap": max(r.get("aligned_gap", 0) for r in data),
        "max_drift": max(
            (b[0] for r in data for b in r.get("drift", [])), default=None
        ),
        "seconds": vals("seconds"),
        "end_mm": vals("final", 1000),
        "theta": vals("fraction_error"),
        "stroke_mm": vals("stroke_error", 1000),
        "mass": vals("mass_error"),
        "diagnostic": cols,
    }


def report(data):
    out = {}
    for regime, noise, key in [
        ("drain", 1, "loss"),
        ("sealed", 1, "sealed"),
        ("drain", 10, "stress"),
        ("aligned", 1, "aligned"),
    ]:
        for t in [False, True]:
            w = [
                r
                for r in data
                if r["regime"] == regime
                and r["noise"] == noise
                and (r["layout"] == "tree") == t
            ]
            if w:
                out[key + ("_trees" if t else "")] = study(w)
    return out


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
