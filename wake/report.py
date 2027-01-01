"""Matched analysis with all refusals retained. World coordinates in metres."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

from cove.report import center, groups

from .policy import common

BASE = Path(__file__).parent
MODES = ("wake", "keystone")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def floor(pair):
    def gain(r):
        a = r["theta"]
        return (1 - a) if r["layout"] == "near" else (1 - a) / a

    a, b = map(gain, pair)
    return 20 * abs(a - b) / (a + b)


def wins(unit, m):
    return all(r[m]["success"] for r in unit)


def paired(data, m):
    units = groups(data)
    total = len(units)
    n = sum(wins(g, m) for g in units)
    ci = binomtest(n, total).proportion_ci()
    done = [r[m] for r in data if "final" in r[m]]
    return {
        "draws": total,
        "passed": n,
        "ci95": list(ci),
        "bodies": len(data),
        "individual": sum(r[m]["success"] for r in data),
        "outcomes": Counter(r[m]["reason"] for r in data),
        "complete": len(done),
        "median_completed": {
            k: center([r[k] for r in done])
            for k in (
                "fraction_error",
                "mass_error",
                "stroke_error",
                "final",
                "seconds",
                "turn",
                "peak_drift",
            )
        },
        "samples": {k: sum(r[m][k] for r in data) for k in ("reads", "acc")},
        "exact_tree_and_site": sum(
            r[m].get("site") == r["site_ref"] and r[m].get("parent") == r["parent_ref"]
            for r in data
        ),
        "exact_frame": sum(r[m].get("event") == r["event_ref"] for r in data),
    }


def summary(data):
    result = {m: paired(data, m) for m in MODES}
    units = groups(data)

    def routed(r):
        return r["wake"].get("choice") == r["needed"]

    result.update(
        routes=Counter(r["wake"].get("choice", "refused") for r in data),
        correct_choice=sum(map(routed, data)),
        all_routed=sum(all(map(routed, g)) for g in units),
        exact_delay=sum(r["wake"].get("delay") == r["delay_ref"] for r in data),
        times=Counter(str(r["wake"].get("decision", 0) / 400) for r in data),
        gains=sum(wins(g, "wake") and not wins(g, "keystone") for g in units),
        losses=sum(not wins(g, "wake") and wins(g, "keystone") for g in units),
    )
    if data[0]["layout"] != "tree" and len(units[0]) == 2:
        result["min_fixed_miss_mm"] = min(floor(g) for g in units)
    return result


def adjustments(data):
    last = [r["wake"]["shots"][-1] for r in data if "final" in r["wake"]]

    def distance(k):
        return np.array([abs(complex(*s[k])) * 1000 for s in last])

    def deviation(s):
        z = complex(*s["before"])
        return 1000 * abs(common(complex(*s["prior"]) - z, complex(*s["estimate"]) - z))

    gaps = np.array([deviation(s) for s in last])
    held = distance("held")
    result = {
        "complete": len(last),
        "median_segment_distance_mm": float(np.median(gaps)),
        "within_0.1mm": int(sum(gaps <= 0.1)),
        "held_mm": float(np.median(held)),
    }
    for k in ("after", "projected"):
        d = distance(k)
        result[k] = {
            "median_mm": float(np.median(d)),
            "closer": int(sum(d < held)),
            "enter": int(sum((held > 1) & (d <= 1))),
            "exit": int(sum((held <= 1) & (d > 1))),
        }
    return result


def report(data):
    out = {}
    for level in (1, 10):
        group = [r for r in data if r["noise"] == level]
        a = {
            l: summary([r for r in group if r["layout"] == l])
            for l in ("near", "far", "tree")
        }
        a["quartets"] = summary([r for r in group if r["layout"] != "tree"])
        a["last"] = adjustments(group)
        a["max_difference"] = {
            k: max(r["wake"].get(k, 0.0) for r in group)
            for k in ("empty_pose", "empty_acc", "blank_gap")
        }
        out[str(level)] = a
    return out


if __name__ == "__main__":
    print(json.dumps(report(rows()), allow_nan=False, indent=2))
