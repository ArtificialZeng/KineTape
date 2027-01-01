"""Aggregate independent draws, keeping each pair intact."""

import json
from collections import Counter, defaultdict
from pathlib import Path
from statistics import median

from .bound import minimax

BASE = Path(__file__).resolve().parent
MODES = ("guided", "plain", "line", "corner", "frozen")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def result(r, mode):
    return r.get(mode, r.get("guided", {}))


def reason(r, mode):
    a = result(r, mode)
    if "tube" not in a:
        return a.get("status", r["decision"])
    if a["tube"] > 0.020:
        return "corridor"
    if not a["placement"]["ok"]:
        return "placement"
    if not a["turn"]["ok"]:
        return "terminal"
    if a["turn"]["peak"] > 0.002:
        return "hold"
    return "pass"


def groups(data):
    by_seed = defaultdict(list)
    for r in data:
        by_seed[r["seed"]].append(r)
    return list(by_seed.values())


def wins(group, mode, key="success"):
    return all(result(r, mode).get(key, False) for r in group)


def center(x):
    return median(x) if x else None


def summary(data):
    units = groups(data)
    started = [r for r in data if r["decision"] == "go"]
    report = {
        "bodies": len(data),
        "draws": len(units),
        "decisions": Counter(r["decision"] for r in data),
        "exact_event": sum(
            bool(r["history"]) and r["history"][-1]["event"] == r["event"] for r in data
        ),
        "event_within_10ms": sum(
            bool(r["history"]) and abs(r["history"][-1]["event"] - r["event"]) <= 4
            for r in data
        ),
        "exact_structure": sum(
            r["site"] == r["site_ref"] and r["parent"] == r["true_parent"]
            for r in started
        ),
        "range_requests": sum(result(r, "guided").get("queries", 0) for r in data),
        "clips": sum(r["clips"] for r in data),
        "frames": sum(r["frames"] for r in data),
        "loaded": sum("early" in r for r in data),
        "early_breaches": sum(r.get("early", 0) > 0.020 for r in data),
        "early_mm": center([r["early"] * 1000 for r in data if "early" in r]),
        "discovery_seconds": center([r["discovery"] for r in started]),
    }
    if data[0]["layout"] == "far":
        gaps = []
        for a, b in units:
            x, y = sorted(1 / r["theta"] - 1 for r in (a, b))
            gaps.append(minimax(20, x, y, 0, 0))
        report["no_range_floor_mm"] = min(gaps)
    for m in MODES:
        if m not in ("guided", "frozen") and all(m not in r for r in data):
            continue
        a = [result(r, m) for r in data]
        ran = [v for v in a if "tube" in v]
        fits = [v for v in a if "theta_error" in v]
        queries = [v for v in a if "radius" in v]
        counts = Counter((wins(g, "guided"), wins(g, m)) for g in units)
        report[m] = {
            "success": sum(wins(g, m) for g in units),
            "both": counts[True, True],
            "guided_only": counts[True, False],
            "control_only": counts[False, True],
            "without_corridor": sum(wins(g, m, "motion") for g in units),
            "breaches": sum(
                any(
                    result(r, m).get(
                        "tube", result(r, m).get("partial_tube", r.get("early", 0))
                    )
                    > 0.020
                    for r in g
                )
                for g in units
            ),
            "reasons_by_body": Counter(reason(r, m) for r in data),
            "completed": len(ran),
            "tube_mm": center([v["tube"] * 1000 for v in ran]),
            "seconds": center([v["seconds"] for v in ran]),
            "placement_mm": center([v["placement"]["error"] * 1000 for v in ran]),
            "hold_mm": center([v["turn"]["peak"] * 1000 for v in ran]),
            "final_mm": center([v["turn"]["error"] * 1000 for v in ran]),
            "parameters": len(fits),
            "fraction_error": center([v["theta_error"] for v in fits]),
            "max_mass_error": center([v["mass_error"] for v in fits]),
            "max_stroke_mm": center([v["stroke_error"] * 1000 for v in fits]),
            "queries": len(queries),
            "slope_ratio": center([v["slope_ratio"] for v in queries]),
            "radius_mm": center([v["radius"] * 1000 for v in queries]),
            "ideal_ratio": center([v["radius"] / v["ideal_radius"] for v in queries]),
            "query_progress": center([v["progress"] for v in ran if "progress" in v]),
        }
    return report


def report(data):
    return {
        f"{layout}_{noise}": summary(
            [r for r in data if r["noise"] == noise and r["layout"] == layout]
        )
        for noise in (1, 10)
        for layout in ("far", "side", "any")
    }


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
