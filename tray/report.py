"""One pair per body and target. Count refusals in every denominator."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

from .policy import TOL

DATA = Path(__file__).with_name("data")
RULES = ("blind", "early", "late", "final")


def load(root=DATA):
    return [json.loads(s) for s in (root / "outcomes.jsonl").read_text().splitlines()]


def passes(row, rule):
    if rule == "final":
        return row["passed"]
    return row.get("prefix_ok", False) and row.get(rule, 1e9) <= TOL


def stats(values):
    a = list(values)
    return (
        {"n": len(a), "min": min(a), "median": median(a), "max": max(a)} if a else None
    )


def summarize(rows):
    pairs = [rows[i : i + 2] for i in range(0, len(rows), 2)]
    for a, b in pairs:
        assert a["seed"] == b["seed"] and not a["kick"] and b["kick"]
    assert len({r["seed"] for r in rows}) == len(pairs)
    t = {}
    for rule in RULES:
        t[rule] = {"pairs": sum(all(passes(r, rule) for r in p) for p in pairs)}
    for key, group in (("quiet", rows[::2]), ("hit", rows[1::2])):
        for rule in RULES:
            t[rule][key] = {
                "passed": sum(passes(r, rule) for r in group),
                "peak_mm": stats(1000 * r[rule] for r in group if rule in r),
                "missed": [r["seed"] for r in group if not passes(r, rule)],
                "adaptive_only": [
                    r["seed"] for r in group if r["passed"] and not passes(r, rule)
                ],
                "control_only": [
                    r["seed"] for r in group if not r["passed"] and passes(r, rule)
                ],
            }
        decided = [r for r in group if "decision" in r]
        last = [r["checks"][-1] for r in decided]
        t[key] = {
            "trials": len(group),
            "action": dict(Counter(r.get("action", "no commitment") for r in group)),
            "decisions_s": dict(Counter(str(r["decision"]) for r in decided)),
            "clock_s": stats(r["decision"] for r in decided),
            "covered": sum(c["covered"] for c in last),
            "location_mm": stats(1000 * c["location"] for c in last),
            "radius_mm": stats(1000 * c["radius"] for c in last),
            "failures": [
                [r["seed"], r.get("error", "miss")] for r in group if not r["passed"]
            ],
            "n_checks": stats(len(r["checks"]) for r in group if r["checks"]),
        }
    t["prefixes"] = {
        "attempted": len(pairs),
        "passed": sum(r.get("prefix_ok", False) for r in rows[::2]),
        "mass_relative": stats(
            abs(r["initial"]["mass"] / r["mass"] - 1)
            for r in rows[::2]
            if "initial" in r
        ),
        "initial_mm": stats(
            1000 * r["initial"]["location"] for r in rows[::2] if "initial" in r
        ),
    }
    return t


if __name__ == "__main__":
    rows = load()
    assert len(rows) == 56
    result = summarize(rows)
    (DATA / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    for k in RULES:
        print(
            k,
            *[result[k][label]["passed"] for label in ("quiet", "hit")],
            result[k]["pairs"],
        )
    print(result["quiet"], result["hit"])
