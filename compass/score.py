"""Separate policy outcomes from the cost of forcing early refusals."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parent
CASES = ("push", "bias")
RULES = ("adaptive", "strict", "late", "trim", "all", "legacy")


def load():
    return [json.loads(p.read_text()) for p in sorted((ROOT / "data").glob("*.json"))]


def outcome(d, c, k):
    return d.get(c, {}).get("rules", {}).get(k, {})


def success(d, c, k, force=False):
    return bool(
        (force or d.get("ready"))
        and d.get("graph")
        and d.get("pickup", 1) <= 0.002
        and d.get("mass_ok")
        and outcome(d, c, k).get("error", 1) <= 0.005
    )


def group(ds, k, force):
    result = {}
    for c in CASES:
        matched = [(d, outcome(d, c, k)) for d in ds if force or d.get("ready")]
        records = [r for _, r in matched if r]
        errors = [r["error"] * 1000 for r in records if "error" in r]
        disks = [
            (r, next(w for w in d[c]["windows"] if w["clock"] == r["clock"]))
            for d, r in matched
            if r.get("mode") == "disk"
        ]
        result[c] = {
            "success": sum(success(d, c, k, force) for d in ds),
            "modes": dict(Counter(r["mode"] for r in records)),
            "errors": len(errors),
            "median_mm": median(errors) if errors else None,
            "max_mm": max(errors, default=None),
            "early": sum(r["clock"] < 1510 for r in records),
            "disk_median_clock_ms": median(r["clock"] for r, w in disks)
            if disks
            else None,
            "disk_strip_violations": sum(not w["valid"] for _, w in disks),
            "disk_truth_outside": sum(
                r["offset_error"] > w["radius"] + 1e-10 for r, w in disks
            ),
        }
    result["both"] = sum(all(success(d, c, k, force) for c in CASES) for d in ds)
    return result


def score(rows):
    ds = [r.get("run", {}) for r in rows]
    table = {
        "seeds": len(rows),
        "orders": sum(d.get("graph", False) for d in ds),
        "pickups": sum(d.get("pickup", 1) <= 0.002 for d in ds),
        "masses": sum(d.get("mass_ok", False) for d in ds),
        "refusals": [r["seed"] for r in rows if not r.get("run", {}).get("ready")],
        "failures": {
            str(r["seed"]): r["run"]["failure"]
            for r in rows
            if "failure" in r.get("run", {})
        },
    }
    for name, force in [("policy", False), ("forced_reach", True)]:
        table[name] = {k: group(ds, k, force) for k in RULES}
    return table


if __name__ == "__main__":
    print(json.dumps(score(load()), indent=2))
