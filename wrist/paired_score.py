"""Preserve every fresh trial and each branch, including shared failures."""

import json
import sys
from pathlib import Path

import numpy as np

from .design import normalized
from .score import ROOT, branch, load, row, stats

METHODS = ("original", "recent", "joint")


def record(d, method):
    return {**d, "reads": [], "branches": {}, **d["policies"].get(method, {})}


def assess(d):
    r = row(d)
    r["axis_error"] = None
    r["angle"] = branch(d, "ordered").get("orientation")
    if "c" in d and set(d["chain"]) <= set(d["off"]):
        ids = [d["off"].index(k) for k in d["chain"]]
        e = normalized(np.array(d["c"])[ids]) - normalized(np.array(d["axes"]))
        r["axis_error"] = float(max(np.linalg.norm(e, axis=1)))
    return r


def compare(ds):
    rows = [{m: assess(record(d, m)) for m in METHODS} for d in ds]
    out = {"n": len(ds)}
    for m in METHODS:
        rs = [r[m] for r in rows]
        t = out[m] = {
            k: sum(r["ordered"][k] for r in rs)
            for k in ("success", "physical", "completed")
        }
        t.update(
            approved=sum(r["approved"] for r in rs),
            misses=sum(bool(r["actual_miss"]) for r in rs),
            spatial=sum(not r["parallel"] and r["ordered"]["success"] for r in rs),
            order=sum(r["final"]["ordered"] for r in rs),
            tilts=sum(r["tilts"] for r in rs),
        )
        for k in ("angle", "axis_error"):
            t[k] = stats([r[k] for r in rs if r[k] is not None])
    for m in METHODS[:2]:
        shared = [
            r
            for r in rows
            if r["joint"]["axis_error"] is not None and r[m]["axis_error"] is not None
        ]
        out["joint_vs_" + m] = {
            "wins": sum(
                r["joint"]["ordered"]["success"] and not r[m]["ordered"]["success"]
                for r in rows
            ),
            "losses": sum(
                r[m]["ordered"]["success"] and not r["joint"]["ordered"]["success"]
                for r in rows
            ),
            "paired": len(shared),
            "lower_axis_error": sum(
                r["joint"]["axis_error"] < r[m]["axis_error"] for r in shared
            ),
        }
    out["results"] = rows
    return out


if __name__ == "__main__":
    print(
        json.dumps(
            compare(load(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "paired")),
            indent=2,
            allow_nan=False,
        )
    )
