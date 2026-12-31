"""Summarize retrospective inference. Never promote an ambiguous set to an exact tree."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def load():
    return json.loads((ROOT / "records.json").read_text())


def summary(rows):
    out = {
        "n": len(rows),
        "carrier": sum(r["carrier"] for r in rows),
        "multi": sum(len(r["actual"]) > 1 for r in rows),
        "active_order": sum(r["chain"] == r["actual"] for r in rows),
        "split": sum(len(r["empty"]) > len(r["loaded"]) for r in rows),
    }
    for phase in ("empty", "loaded"):
        out[phase] = {
            "candidates": sum(len(r[phase]) for r in rows),
            "includes_truth": sum(r["expected"] in r[phase] for r in rows),
            "unique_correct": sum(r[phase] == [r["expected"]] for r in rows),
            "counts": {
                str(j): sum(len(r[phase]) == j for r in rows)
                for j in sorted({len(r[phase]) for r in rows})
            },
        }
    return out


if __name__ == "__main__":
    print(json.dumps(summary(load()), indent=2))
