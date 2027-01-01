"""Post-study stress on existing discovery prefixes. No continuation beyond a saved stop."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .policy import discover
from .report import rows

G = 9.80665
LEVELS = (16, 8, 4)


class EndOfRecord(Exception):
    pass


def run(case):
    root, r = case
    with np.load(
        root / f"{r['seed']}-{r['kind']}-{r['layout']}.npz", allow_pickle=False
    ) as z:
        obs = z["obs"]
        a = z["acc"]
    out = {"peak": float(max(abs(a)) / G)}
    for limit in LEVELS:
        cap = G * limit
        acc = np.clip(a.real, -cap, cap) + 1j * np.clip(a.imag, -cap, cap)
        changed = int(np.count_nonzero(acc != a))
        index = 0

        def read(cmd, acc=acc):
            nonlocal index
            before = index
            index += len(cmd)
            if index > len(obs):
                raise EndOfRecord()
            return obs[before:index], acc[max(0, before - 2) : index - 2]

        row = {
            "affected": changed > 0,
            "clipped": changed,
            "censored": False,
            "admit": False,
            "correct": False,
            "wrong": False,
        }
        if not changed:
            row["admit"] = "active" in r
            row["correct"] = (
                row["admit"]
                and r["fit_parent"] == r["parent"]
                and r["fit_site"] == r["site"]
                and r["history"][-1]["event"] == r["event"]
            )
        else:
            try:
                hist, k = discover(r["n"], complex(*r["goal"]), read)
            except EndOfRecord:
                row["censored"] = True
            else:
                if k is not None:
                    row["admit"] = True
                    row["correct"] = bool(
                        k.body.site == r["site"]
                        and k.body.parent.tolist() == r["parent"]
                        and hist[-1]["event"] == r["event"]
                    )
        row["wrong"] = row["admit"] and not row["correct"]
        out[limit] = row
    return out


def analyze(root, jobs):
    cohort = rows()
    with ProcessPoolExecutor(jobs) as pool:
        data = list(pool.map(run, [(root, r) for r in cohort]))
    return {
        "runs": len(data),
        "peak_norm_g": [
            float(v) for v in np.quantile([s["peak"] for s in data], [0, 0.5, 1])
        ],
        "by_axis_limit_g": {
            level: {k: sum(s[level][k] for s in data) for k in data[0][level]}
            for level in LEVELS
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    print(json.dumps(analyze(args.root, args.jobs), indent=2))
