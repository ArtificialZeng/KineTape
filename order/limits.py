"""Post hoc reach diagnostics for the four requests for more information."""

import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from tare.goal import target

from .reach import search
from .report import read


def blind(o, W, P, z, start, dq, height):
    f = SimpleNamespace(order=o, W=W, P=P, up=z)
    return search(W, P, *target(f, start, dq, height))


def score(folder):
    decisions = []
    for row in read("scores"):
        if row["new"]["stop"] != "measure":
            continue
        with np.load(folder / f"{row['seed']}.npz") as x:
            boxes = blind(
                np.array(row["order"]),
                x["new_W"],
                x["new_P"],
                x["new_up"],
                *x["a"][row["estimated"]],
                row["height"],
            )
        decisions.append(
            {
                "seed": row["seed"],
                "estimated_model": boxes,
                "excluded": boxes[-1][1] == 0,
            }
        )
    return decisions


def oracle(folder, row):
    from tare.blind import HiddenServo
    from tare.score import objective

    s = HiddenServo(row["seed"], row["axes"], "load")
    s.r.goal = row["height"]
    with np.load(folder / f"{row['seed']}.npz") as x:
        s.start = x["start"]
        s.velocity = x["velocity"]
    r = s.r
    goal, U, _ = objective(s)
    W = r.W[r.path]
    return search(W, r.V[r.path] + np.cross(W, r.home), goal - r.home, U)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--oracle", action="store_true")
    args = ap.parse_args()
    rows = score(args.folder)
    if args.oracle:
        index = {r["seed"]: r for r in read("scores")}
        for case in rows:
            r = index[case["seed"]]
            if not r["new"]["pass"]:
                case["oracle_model"] = oracle(args.folder, r)
    print(json.dumps(rows, indent=2))
