"""Compare paired policies without running any new physics."""

import json
from pathlib import Path

from scipy.stats import spearmanr


def result(r):
    if r["passed"]:
        return "pass"
    if r["stop"] == "refused":
        return "decline"
    return "failure"


def summarize(rows):
    def tally(group):
        return {
            k: sum(result(r) == k for r in group)
            for k in ["pass", "failure", "decline"]
        }

    old = [r["previous"] for r in rows]
    scored = []
    changes = []
    for r in rows:
        baseline = r["previous"]
        if baseline["stop"] != "open-loop":
            continue
        note = next(a for a in r["attempts"] if "allow" in a)
        if "score" in note:
            scored.append([note["score"], note["width"], baseline["hold"]])
        if r["changed"]:
            changes.append(
                {
                    "seed": r["seed"],
                    "old": result(baseline),
                    "new": result(r),
                    "old_hold": baseline["hold"],
                    "new_hold": r.get("hold"),
                    "score": note.get("score"),
                }
            )
    a, b, y = zip(*scored, strict=True)
    return {
        "old": tally(old),
        "new": tally(rows),
        "rank_count": len(y),
        "sensitivity_spearman": float(spearmanr(a, y).statistic),
        "width_spearman": float(spearmanr(b, y).statistic),
        "changed": changes,
    }


if __name__ == "__main__":
    root = Path(__file__).resolve().parent / "data"
    rows = [json.loads(s) for s in (root / "paired.jsonl").read_text().splitlines()]
    (root / "summary.json").write_text(json.dumps(summarize(rows), indent=2) + "\n")
