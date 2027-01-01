"""Post-study sensitivity check. Match the constant bias across sensor placements."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .plant import Robot
from .policy import discover
from .report import rows
from .study import continuation, filename


def check(arg):
    root, r, far = arg
    m = Robot(r["seed"], r["kind"], r["noise"], "side", range_sd=0.004)
    assert m.site == r["site"]
    assert m.bias == complex(*r["bias"])
    m.bias = complex(*far["bias"])
    m.range_error = far["range_error"]
    hist, k = discover(m.n, m.goal, m.observe)
    assert k is not None and k.body.h is not None
    packet = {}
    log = continuation(m, k, "active", packet)
    assert log["queries"] == 0
    with np.load(root / filename(r), allow_pickle=False) as z:
        gap = float(np.max(abs(packet["command"] - z["command"])))
    old = r["active"]
    outcome = log["success"] == old["success"]
    structure = (
        k.body.parent.tolist() == r["fit_parent"] and k.body.site == r["fit_site"]
    )
    gate = all(
        (a["state"], a["event"]) == (b["state"], b["event"])
        for a, b in zip(hist, r["history"], strict=True)
    )
    dist = max(
        abs(log[key]["error"] - old[key]["error"]) for key in ("placement", "turn")
    )
    return (
        gate and structure,
        outcome,
        gap,
        dist,
        abs(log["turn"]["peak"] - old["turn"]["peak"]),
    )


def audit(root, jobs):
    data = rows()
    far = {(r["seed"], r["kind"]): r for r in data if r["layout"] == "far"}
    tasks = [
        (root, r, far[(r["seed"], r["kind"])]) for r in data if r["layout"] == "side"
    ]
    with ProcessPoolExecutor(jobs) as pool:
        results = list(pool.map(check, tasks))
    return {
        "runs": len(tasks),
        "changes_in_drawn_bias": sum(a["bias"] != b["bias"] for _, a, b in tasks),
        "changes_in_unused_range_error": sum(
            a["range_error"] != b["range_error"] for _, a, b in tasks
        ),
        "matching_gate_and_structure": sum(x[0] for x in results),
        "matching_result": sum(x[1] for x in results),
        "max_command_difference": max(x[2] for x in results),
        "max_target_difference": max(x[3] for x in results),
        "max_peak_difference": max(x[4] for x in results),
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    opt = p.parse_args()
    print(json.dumps(audit(opt.root, opt.jobs), indent=2))
