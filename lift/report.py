"""Separate the chosen action from evaluation-only alternatives."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

DATA = Path(__file__).with_name("data")


def read():
    return [json.loads(s) for s in (DATA / "results.jsonl").read_text().splitlines()]


def stats(x):
    return [min(x), median(x), max(x)] if x else None


def summary(rows):
    selected = [
        r[r["chosen"]] for r in rows if r.get("chosen") in ("one", "direct", "lift")
    ]
    out = {
        "trials": len(rows),
        "pickups": sum(r["pickup"] for r in rows),
        "decisions": dict(Counter(r.get("chosen", "none") for r in rows)),
        "passes": sum(z["both"] for z in selected),
        "denied": len(rows) - len(selected),
        "missed": [
            r["seed"]
            for r in rows
            if not r.get(r.get("chosen", ""), {}).get("both", False)
        ],
    }
    for k in (
        "remaining",
        "rotation",
        "mass",
        "hold_gap",
        "first_gap",
        "second_gap",
        "tenth_ratio",
        "fit",
        "dock_speed",
    ):
        out[k] = stats([r[k] for r in rows if k in r])
    for tag in ("selected", "one", "direct", "lift"):
        plans = (
            selected
            if tag == "selected"
            else [r[tag] for r in rows if tag in r and "both" in r[tag]]
        )
        s = out[tag] = {
            "count": len(plans),
            "admitted": sum(z["allow"] for z in plans),
            "passed": sum(z["both"] for z in plans),
        }
        for k in ("point", "angle", "maximum"):
            s[k] = stats(
                [
                    max(z["base"][k], z["twin"][k])
                    for z in plans
                    if k in z.get("base", {}) and k in z.get("twin", {})
                ]
            )
        for k in ("gap", "peak", "travel"):
            s[k] = stats([z[k] for z in plans if k in z])
    out["gap_reduction"] = stats(
        [r["direct"]["gap"] / r["lift"]["gap"] for r in rows if "lift" in r]
    )
    return out


if __name__ == "__main__":
    rows = read()
    assert len(rows) == 28
    (DATA / "summary.json").write_text(json.dumps(summary(rows), indent=2) + "\n")
