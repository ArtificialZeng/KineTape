"""Summaries of measured outcomes, keeping every scheduled attempt."""

import json
from pathlib import Path
from statistics import median

import numpy as np

DATA = Path(__file__).with_name("data")


def read():
    return [json.loads(s) for s in (DATA / "results.jsonl").read_text().splitlines()]


def span(values):
    return [float(min(values)), float(median(values)), float(max(values))]


def summary(rows):
    out = {}
    for task in ["lift", "translate", "random", "half", "rotation"]:
        cases = [
            r
            for r in rows
            if r["task"] == task
            or (task == "rotation" and r["task"] in ("half", "random"))
        ]
        z = out[task] = {
            "attempts": len(cases),
            "passes": sum(r["passed"] for r in cases),
            "reads": [r.get("count") for r in cases],
            "observation_gap": max(r.get("observation_gap", 0.0) for r in cases),
        }
        for key in ["direct", "composed"]:
            plans = [r[key] for r in cases if key in r]
            if plans:
                z[key] = v = {
                    "both": sum(p["both"] for p in plans),
                    "peak_torque": span([p["peak"] for p in plans]),
                    "travel_deg": span(
                        [np.rad2deg(sum(map(abs, p["angles"]))) for p in plans]
                    ),
                }
                v["worst_mm"] = span(
                    [
                        1000 * max(p["base"]["point"], p["alternative"]["point"])
                        for p in plans
                    ]
                )
                v["worst_deg"] = span(
                    [
                        np.rad2deg(max(p["base"]["angle"], p["alternative"]["angle"]))
                        for p in plans
                    ]
                )
                rad = [p["radius"] for p in plans if p["radius"] is not None]
                if rad:
                    v["radius"] = span(rad)
    r = [r for r in rows if "direct" in r]
    out["inertia_gap"] = span([abs(a["hidden"] - a["alternative"]) for a in r])
    out["moment_ratio"] = span([a["composed"]["peak"] / a["direct"]["peak"] for a in r])
    return out


if __name__ == "__main__":
    rows = read()
    assert len(rows) == 48
    (DATA / "summary.json").write_text(json.dumps(summary(rows), indent=2) + "\n")
