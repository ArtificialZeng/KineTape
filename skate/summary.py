"""Statistics for the separate transfer cohort."""

import json
from pathlib import Path

from scipy.stats import binomtest

from .report import arm, med


def rows():
    return json.loads(Path("skate/transfer.json").read_text())


def stats(data):
    hits = sum(r["hit"] for r in data)
    return {
        "n": len(data),
        "hit": hits,
        "ci": list(binomtest(hits, len(data)).proportion_ci()),
        "stopped": sum(r["state"] == "stop" for r in data),
        "false": sum(r["state"] == "stop" and not r["hit"] for r in data),
        "updated": sum(bool(r["events"]) for r in data),
        "net": med(r["net_mm"] for r in data if "net_mm" in r),
        "rms": med(r["profile_rms_mm"] for r in data if "profile_rms_mm" in r),
    }


def summary():
    result = {}
    data = rows()
    for group in ("slow", "jump", "steady"):
        cases = [r for r in data if r["group"] == group]
        batch = {n: stats([arm(r, n) for r in cases]) for n in ["cone", "step"]}
        pos = sum(r["cone"]["hit"] and not arm(r, "step")["hit"] for r in cases)
        neg = sum(arm(r, "step")["hit"] and not r["cone"]["hit"] for r in cases)
        result[group] = {
            **batch,
            "cone_only": pos,
            "step_only": neg,
            "p": binomtest(pos, pos + neg).pvalue if pos + neg else 1.0,
        }
    return result


if __name__ == "__main__":
    print(json.dumps(summary(), indent=2, allow_nan=False))
