"""Read the archive without importing either the controller or simulator."""

import json
from pathlib import Path
from statistics import median

from scipy.stats import binomtest


def read():
    return json.loads(Path("skate/scores.json").read_text())


def arm(row, key):
    result = row[key]
    return row[result] if isinstance(result, str) else result


def med(items):
    a = list(items)
    return {"n": len(a), "median": median(a) if a else None}


def aggregate(rows, key):
    data = [arm(r, key) for r in rows]
    hit = sum(r["hit"] for r in data)
    stops = sum(r["state"] == "stop" for r in data)
    stats = {
        k: med(r[k] for r in data if k in r)
        for k in (
            "mm",
            "abs_error",
            "k_error",
            "gamma_error",
            "onset_error",
            "first_mm",
            "change_mm",
            "lag_error",
            "normal_deg",
            "pivot_mm",
            "line_mm",
            "ticks",
        )
    }
    return {
        "n": len(data),
        "hit": hit,
        "interval": list(binomtest(hit, len(data)).proportion_ci()),
        "guides": sum(r["guide"] for r in data),
        "stops": stops,
        "false": stops - hit,
        "lost_during_hold": sum(
            r["state"] == "stop" and r["at_stop"] <= 1 and not r["hit"] for r in data
        ),
        "budget": sum(r["state"] == "budget" for r in data),
        "tree": sum(r.get("tree", False) for r in data),
        "accepted": sum("fit" in r for r in data),
        "correct": sum(r.get("correct", False) for r in data),
        "seen": sum(bool(r["events"]) for r in data),
        "detected": sum(r.get("detected", False) for r in data),
        "joint": sum(
            bool(r["hit"] and r.get("tree") and r.get("correct") and r.get("detected"))
            for r in data
        ),
        "before": med(r["predictions"][0][2] for r in data if r["predictions"]),
        "after": med(r["predictions"][0][3] for r in data if r["predictions"]),
        "medians": stats,
    }


def compare(rows, key):
    pos = neg = 0
    for r in rows:
        a, b = r["adaptive"]["hit"], arm(r, key)["hit"]
        pos += a and not b
        neg += b and not a
    return {
        "adaptive_only": pos,
        "alternative_only": neg,
        "p": binomtest(pos, pos + neg).pvalue if pos + neg else 1.0,
    }


def report():
    rows = read()
    result = {}
    for group in ("tip", "steady", "fork", "random"):
        cases = [r for r in rows if r["group"] == group]
        options = ["pivot", "frozen"] if "pivot" in cases[0] else ["always", "never"]
        result[group] = {k: aggregate(cases, k) for k in ["adaptive", *options]}
        result[group]["paired"] = {k: compare(cases, k) for k in options}
    return result


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))
