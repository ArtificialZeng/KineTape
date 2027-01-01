"""Separate estimates for additional matched controls and the new decision study."""

import json
from collections import Counter

from .report import paired, read


def additional(rows, controls, edges):
    assert [r["seed"] for r in rows] == [r["seed"] for r in controls]
    assert [r["seed"] for r in edges] == list(range(520300, 520336))
    methods = {}
    for key in ("threshold", "dp", "peel"):
        runs = [x[key] for x in controls]
        methods[key] = {
            "pass": sum(r["pass"] for r in runs),
            "commit": sum(r["commit"] for r in runs),
            "new_forks": sum(r["source"] == key for r in runs),
            "vs_order": paired(
                [r["pass"] for r in runs], [r["new"]["pass"] for r in rows]
            ),
        }
    ex = [r for r in edges if r["decision"] == "excluded"]
    counts = Counter(r["decision"] for r in edges)
    return {
        "controls": methods,
        "boundary": {
            "n": len(edges),
            "detected": sum(r["estimated"] is not None for r in edges),
            "exact_time": sum(r["estimated"] == r["event"] for r in edges),
            "pull_alarms": sum(r["pull"] is not None for r in edges),
            "order": sum(r.get("order") == r["path"] for r in edges),
            "decisions": dict(counts),
            "visits_without_search": sum(
                r.get("baseline", {}).get("stop") == "measure" for r in edges
            ),
            "visits_with_search": counts["visit"],
            "baseline_pass": sum(r["baseline_pass"] for r in edges),
            "lost": sum(r["baseline_pass"] for r in ex),
            "pass": sum(r["pass"] for r in edges),
            "after_visit_pass": sum(
                r["pass"] and r["decision"] == "visit" for r in edges
            ),
            "wrong": [
                r["seed"] for r in edges if r["commit"] and not r["forced"]["ok"]
            ],
            "errors": [[r["seed"], r["error"]] for r in edges if "error" in r],
            "oracle_excluded": sum(r["oracle_boxes"][-1][1] == 0 for r in ex),
            "oracle_unresolved": [
                r["seed"] for r in ex if r["oracle_boxes"][-1][1] > 0
            ],
            "counterexamples": [
                r["seed"]
                for r in ex
                if r["forced"]["ok"] or r["diagnosis"]["exact_geometry_ik"]["ok"]
            ],
        },
    }


if __name__ == "__main__":
    print(
        json.dumps(
            additional(read("scores"), read("controls"), read("boundary")), indent=2
        )
    )
