"""Paired arbitrary-marker simulations. Reuse the two common motions."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from stranger.batch import SHAPES, dump

from .arena import trial


def case(i):
    return trial(87000 + i, [5, 7, 9, 11][i % 4], SHAPES[i // 4])


def report(rows):
    result = {}
    for mode in ["fixed", "cycle", "active", "vertical"]:
        if mode == "vertical":
            a = [
                r["fixed"].get(
                    "vertical",
                    {
                        "reads": r["fixed"]["reads"],
                        "passed": False,
                        "stop": "no certificate",
                    },
                )
                for r in rows
            ]
        else:
            a = [r[mode] for r in rows]
        t = [r["test"] for r in a if "test" in r]
        out = {
            "count": len(a),
            "passed": sum(r["passed"] for r in a),
            "stops": {
                s: sum(r["stop"] == s for r in a)
                for s in sorted({r["stop"] for r in a})
            },
            "total_reads": sum(r["reads"] for r in a),
            "committed_counts": {
                k: sum(r["stop"] == "committed" and r["reads"] == k for r in a)
                for k in range(2, 10)
            },
        }
        if t:
            out.update(
                worst_error=max(r["max_error"] for r in t),
                worst_bound=max(max(r["radius"]) for r in t),
                max_hold_mm=1000 * max(r["held"]["worst_goal"] for r in t),
                held_without_switch=sum(
                    int(r["unchanged"]["worst_goal"] <= 0.002) for r in t
                ),
                held_prior=sum(int(r["prior"]["worst_goal"] <= 0.002) for r in t),
                wide_mass=sum(
                    int(max(np.subtract(r["mass_hi"], r["mass_lo"])) >= 0.20) for r in t
                ),
                min_slack=min(r["slack"] for r in t),
            )
        result[mode] = out
    return result


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(4) as pool:
        for d in pool.map(case, range(24)):
            print(
                d["active"]["seed"],
                *(f"{m} {r['stop']} {r['reads']} {r['passed']}" for m, r in d.items()),
                flush=True,
            )
            rows.append(d)
            with (dest / "cases.jsonl").open("w" if len(rows) == 1 else "a") as f:
                f.write(dump(d) + "\n")
    (dest / "summary.json").write_text(json.dumps(report(rows), indent=2) + "\n")
