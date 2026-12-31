"""Frozen evaluation. Each seed is run once, with four continuations from one state."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .trial import LIMIT, RAMP, trial


def safe(m):
    return bool(
        m["height_mm"] <= 0.1
        and m["tilt_deg"] <= 0.1
        and m["min_normal_N"] > 0.0
        and m["peak_command"] <= LIMIT
    )


def case(seed):
    L = (
        8
        if seed < 62024 or 62048 <= seed < 62054
        else (16 if 62040 <= seed < 62048 else 12)
    )
    row, trace = trial(seed, L, seed in (62000, 62048), RAMP if seed < 62048 else 0)
    s = row["survey"]
    s["pass"] = safe(s) and not s["contaminated"] and all(a == b for a, b in s["roles"])
    for m in row["outcomes"].values():
        m["task_pass"] = safe(m) and all(m["matches"])
        m["full_pass"] = s["pass"] and m["task_pass"]
    return row, trace


def stats(rows):
    def summary(a):
        return {
            k: float(v)
            for k, v in zip(("min", "median", "max"), np.percentile(a, [0, 50, 100]))
        }

    result = {}
    for group, R in [("ramp", rows[:48]), ("step", rows[48:])]:
        g = result[group] = {
            "count": len(R),
            "links": sum(r["links"] for r in R),
            "sites": sum(r["L"] ** 2 for r in R),
        }
        s = [r["survey"] for r in R]
        g["survey_pass"] = sum(x["pass"] for x in s)
        g["no_support"] = [r["seed"] for r in R if r["survey"]["min_normal_N"] <= 0]
        g["contaminated"] = sum(x["contaminated"] for x in s)
        g["missed_roles"] = sum(b - a for x in s for a, b in x["roles"])
        for k in [
            "height_mm",
            "tilt_deg",
            "min_contacts",
            "min_normal_N",
            "peak_command",
            "max_pose_error",
            "max_edge_or_diag_error",
        ]:
            g[k] = summary([x[k] for x in s])
        for name in R[0]["outcomes"]:
            a = [r["outcomes"][name] for r in R]
            g[name] = {
                "task_pass": sum(x["task_pass"] for x in a),
                "full_pass": sum(x["full_pass"] for x in a),
                "failures": [
                    r["seed"] for r in R if not r["outcomes"][name]["task_pass"]
                ],
            }
            for k in ["height_mm", "tilt_deg", "min_normal_N", "peak_command"]:
                g[name][k] = summary([x[k] for x in a])
    return result


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(5) as pool:
        for r, trace in pool.map(case, range(62000, 62060)):
            rows.append(r)
            if len(trace["survey"]):
                np.savez_compressed(dest / f"trace-{r['seed']}.npz", **trace)
            print(
                r["seed"],
                r["survey"]["pass"],
                r["outcomes"]["updated"]["height_mm"],
                flush=True,
            )
            (dest / "cases.json").write_text(json.dumps(rows, indent=2) + "\n")
    (dest / "summary.json").write_text(json.dumps(stats(rows), indent=2) + "\n")
