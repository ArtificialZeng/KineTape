"""Post hoc order uncertainty for the first destination at fixed inferred twists."""

import argparse
import json
from pathlib import Path

import numpy as np

from .envelope import allowance, thresholds
from .peel import violation


def audit(row, raw):
    if "new_W" not in raw:
        return {"seed": row["seed"], "available": False}
    o = np.array(row["order"])
    W, P = raw["new_W"], raw["new_P"]
    q = raw["new_reference"][o]
    start, dq = raw["a"][row["estimated"]][:, o]
    D = np.max(abs(raw["D"]), axis=0)
    cost = violation(D, o)
    true = violation(D, row["path"]) if set(o) == set(row["path"]) else None
    C = thresholds(D, o)
    i, j = np.triu_indices(len(o), 1)
    budget = allowance(W, P, list(zip(i, j, strict=True)), q, start, dq) * [
        1000.0,
        180 / np.pi,
    ]
    np.testing.assert_allclose(
        C[j, i].min(),
        row["bounds"][1] if cost < C[j, i].min() else row["bounds"][0],
        rtol=1e-7,
    )
    return {
        "seed": row["seed"],
        "available": True,
        "chosen": cost,
        "true": true,
        "pairs": [
            [int(o[a]), int(o[b]), float(C[b, a]), float(mm), float(deg)]
            for a, b, (mm, deg) in zip(i, j, budget, strict=True)
        ],
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    folder = ap.parse_args().folder
    rows = json.loads((folder / "scores.json").read_text())
    result = []
    for row in rows:
        with np.load(folder / f"{row['seed']}.npz") as raw:
            result.append(audit(row, raw))
    print(json.dumps(result, indent=2))
