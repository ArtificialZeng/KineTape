"""Separate the chosen action from evaluation-only alternatives."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

DATA = Path(__file__).with_name("data")


def read(folder=DATA):
    return [json.loads(s) for s in (folder / "results.jsonl").read_text().splitlines()]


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
        [
            r["direct"]["gap"] / r["lift"]["gap"]
            for r in rows
            if "lift" in r and "direct" in r
        ]
    )
    return out


def paired(rows):
    z = summary(rows)
    old = []
    changes = []
    for r in rows:
        if r.get("changed"):
            old.append({**r, "chosen": "one"})
            changes.append(
                {
                    "seed": r["seed"],
                    "was": r["one"]["both"],
                    "now": r.get(r["chosen"], {}).get("both", False),
                    "separation": r.get("second_separation"),
                }
            )
        else:
            old.append(r)
    a = summary(old)
    z.update(
        changes=changes,
        previous={
            "passes": a["passes"],
            "missed": a["missed"],
            "decisions": a["decisions"],
            "denied": a["denied"],
        },
    )
    return z


if __name__ == "__main__":
    rows = read()
    assert len(rows) == 28
    (DATA / "summary.json").write_text(json.dumps(summary(rows), indent=2) + "\n")
    more = read(DATA / "pose")
    assert len(more) == 28
    (DATA / "pose/summary.json").write_text(json.dumps(paired(more), indent=2) + "\n")
    last = read(DATA / "robust")
    assert len(last) == 28
    (DATA / "robust/summary.json").write_text(json.dumps(paired(last), indent=2) + "\n")
