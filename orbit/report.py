"""Recount published outcomes. Distances in meters and times in seconds."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

DATA = Path(__file__).with_name("data")


def read(kind):
    return [
        json.loads(line) for line in (DATA / (kind + ".jsonl")).read_text().splitlines()
    ]


def summary(rows):
    launched = [r for r in rows if "hold" in r]
    s = {
        "count": len(rows),
        "passed": sum(r["passed"] for r in rows),
        "declined": len(rows) - len(launched),
        "bad_launches": sum(not r["passed"] for r in launched),
    }
    for k in (
        "samples",
        "commit",
        "remaining",
        "hold",
        "maximum",
        "idle_peak",
        "at_seven",
        "at_four",
    ):
        vals = [r[k] for r in launched if k in r]
        if vals:
            s[k] = [min(vals), median(vals), max(vals)]
    for k in ("at_four", "at_seven"):
        if k in s:
            s["closer"] = sum(r["remaining"] < r[k] for r in launched)
    return s


def report():
    out = {
        k: summary([r for r in read("results") if r["cohort"] == k])
        for k in ("precise", "noise")
    }
    for k in ("ten", "approach", "adaptive"):
        out[k] = summary(read(k))
    names = {}
    for r in read("adaptive"):
        names.setdefault(r["name"], []).append(r["samples"])
    out["adaptive"]["by_model"] = names
    out["adaptive"]["actions"] = dict(
        Counter(a["why"] for r in read("adaptive") for a in r["decisions"])
    )
    pairs = read("paired")
    s = out["paired"] = summary([g for r in pairs for g in r["goals"]])
    s["bodies"] = len(pairs)
    s["stops"] = [[g.get("samples") for g in r["goals"]] for r in pairs]
    s["by_task"] = [summary([r["goals"][i] for r in pairs]) for i in range(3)]
    return out


if __name__ == "__main__":
    (DATA / "report.json").write_text(json.dumps(report(), indent=2) + "\n")
