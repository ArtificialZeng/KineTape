"""Held-out paired compensation study and decision diagnostics."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

from .closure import discover, steer
from .report import win
from .study import plain, trial

GROUPS = {"shift": (2315000, 80), "noise": (2316000, 40)}
ARMS = ("closure", "drift")


def one(args):
    return trial(args, discover, steer, ARMS)


def gate(d, arm):
    if arm not in d or d[arm]["status"] != "stop":
        return False
    s = d[arm]
    return (
        np.linalg.norm(np.subtract(s["observed"][-1], d["goal"])) + s["reserve"]
        <= 0.001
    )


def summary(rows):
    out = {"N": len(rows)}
    completed = [d for d in rows if ARMS[0] in d]
    out["withheld"] = len(rows) - len(completed)
    assert all(
        d["closure"]["positions"][0] == d["drift"]["positions"][0] for d in completed
    )
    for arm in ARMS:
        first = [
            1000
            * np.linalg.norm(np.subtract(d[arm]["positions"][0], d[arm]["observed"][0]))
            for d in completed
        ]
        out[arm] = {
            "observation_mm": np.percentile(first, [50, 90, 100]).tolist(),
            "pass": sum(win(d, arm) for d in rows),
            "false": sum(
                d[arm]["status"] == "stop" and not win(d, arm) for d in completed
            ),
            "gated_pass": sum(int(gate(d, arm) and win(d, arm)) for d in completed),
            "gated_false": sum(
                int(gate(d, arm) and not win(d, arm)) for d in completed
            ),
        }
    b = sum(win(d, "closure") and not win(d, "drift") for d in rows)
    r = sum(win(d, "drift") and not win(d, "closure") for d in rows)
    out.update(
        closure_only=b,
        drift_only=r,
        paired_p=binomtest(b, b + r).pvalue if b + r else 1.0,
    )
    return out


if __name__ == "__main__":
    file = Path("recoil/closure.json")
    if len(sys.argv) > 1:
        out = Path(sys.argv[1])
        out.mkdir(parents=True, exist_ok=False)
        todo = [
            (i, kind, out)
            for kind, (lo, n) in GROUPS.items()
            for i in range(lo, lo + n)
        ]
        with ProcessPoolExecutor(int(sys.argv[2])) as pool:
            data = list(pool.map(one, todo))
        file.write_text(
            json.dumps(data, default=plain, allow_nan=False, separators=(",", ":"))
            + "\n"
        )
    data = json.loads(file.read_text())
    print(
        json.dumps(
            {g: summary([d for d in data if d["group"] == g]) for g in GROUPS}, indent=2
        )
    )
