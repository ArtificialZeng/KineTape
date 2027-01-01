"""Compute paired body-level outcomes from the immutable per-flight scores."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

SEVEN = ["healthy"] + [f"hold{i}" for i in range(6)]
EXTRA = ["early_off", "early_hold", "late_off"]
ALL = SEVEN + EXTRA
ARMS = ["adaptive", "wait", "shared", "ignore", "move"]


def stats(xs):
    return np.quantile(xs, [0.5, 0.9, 1]).tolist() if xs else None


def chosen(event, arm):
    if not event:
        return {}
    return event[event["use"] if arm == "adaptive" else arm]


def route(r):
    return max(r["survey"]) <= 2


def passed(r, names, arm):
    return route(r) and all(
        chosen(r["events"].get(k), arm).get("success", False) for k in names
    )


def pair(rows, arm):
    wins = losses = 0
    for r in rows:
        a = passed(r, SEVEN, "adaptive")
        b = passed(r, SEVEN, arm)
        wins += a and not b
        losses += b and not a
    return {
        "wins": wins,
        "losses": losses,
        "p": binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
    }


def score(rows, names, arm):
    samples = [(r, r["events"].get(k)) for r in rows for k in names]
    items = [(r, chosen(e, arm)) for r, e in samples if e]
    plans = [s for _, s in items if "deg" in s]
    result = {
        "branches": len(samples),
        "plans": len(plans),
        "fourth": sum(s["success"] for _, s in items),
        "route": sum(route(r) and s["success"] for r, s in items),
        "every_route": sum(passed(r, names, arm) for r in rows),
    }
    if arm not in ("ignore", "shared"):
        result.update(
            correct=sum(s["correct"] for _, s in items),
            all_correct=sum(
                bool(r["events"])
                and all(chosen(r["events"][k], arm)["correct"] for k in names)
                for r in rows
            ),
            moved=sum(
                arm == "move" or (arm == "adaptive" and e["ask"])
                for _, e in samples
                if e
            ),
        )
    if arm == "adaptive":
        accepted = [s for s in plans if s["confident"]]
        progress = [chosen(e, arm)["progress"] for _, e in samples if e and e["ask"]]
        result.update(
            confident=len(accepted),
            false_accept=sum(not s["success"] for s in accepted),
            missed_success=sum(s["success"] and not s["confident"] for s in plans),
            peak=stats([s["peak"] for s in plans]),
            held=stats([s["deg"] for s in plans]),
            advances=sum(x > 0 for x in progress),
            progress=stats(progress),
            calls=stats([s["calls"] for s in plans]),
            predicted=dict(Counter(s["verdict"]["mode"] for _, s in items)),
        )
    return result


def summary(rows):
    models = [r["model"] for r in rows if "model" in r]
    hits = sum(passed(r, SEVEN, "adaptive") for r in rows)
    ci = binomtest(hits, len(rows)).proportion_ci()
    return {
        "bodies": len(rows),
        "survey": sum(map(route, rows)),
        "survey_deg": stats([max(r["survey"]) for r in rows]),
        "invalid": dict(Counter(r["invalid"] for r in rows if "invalid" in r)),
        "models": len(models),
        "correct_tree": sum(m["tree"] for m in models),
        "identical": sum(r.get("identical", False) for r in rows),
        "rank": dict(Counter(m["rank"] for m in models)),
        "scale": stats([m["scale"] for m in models]),
        "metric": stats([m["relative"] for m in models]),
        "primary": {a: score(rows, SEVEN, a) for a in ARMS},
        "ci": [ci.low, ci.high],
        "paired": {a: pair(rows, a) for a in ARMS[1:]},
        "all": {a: score(rows, ALL, a) for a in ARMS if a != "shared"},
        "by_case": {
            name: {a: score(rows, keys, a) for a in ARMS if a != "shared"}
            for name, keys in [
                ("healthy", SEVEN[:1]),
                ("late_hold", SEVEN[1:]),
                *((k, [k]) for k in EXTRA),
            ]
        },
    }


if __name__ == "__main__":
    rows = json.loads(Path(__file__).with_name("scores.json").read_text())
    obj = {"combined": summary(rows)}
    for group in ["serial", "tree"]:
        obj[group] = summary([r for r in rows if r["group"] == group])
    print(json.dumps(obj, indent=2, allow_nan=False))
