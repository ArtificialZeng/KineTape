"""An idle port is never commanded under a stated absolute sensor error cap."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .follow import run

CAP = 0.003


def contrast(X0, y0, X, z, cap=CAP):
    """Lower bound on per-channel perturbation needed to explain inactivity."""
    T = X @ np.linalg.pinv(X0)
    d = z[:, 6:] - T @ y0[:, 6:]
    c = d.T @ T
    # Use the same contrast for the observed gap and its worst possible error.
    gap = np.sum(d * d, axis=0)
    budget = abs(d).sum(axis=0) + abs(c).sum(axis=1)
    margin = gap - cap * budget
    return np.flatnonzero(margin > 1.0e-8), gap / np.maximum(budget, 1.0e-30)


def screen(m, X0, y0, X, z):
    original = m.active
    active, lower = contrast(X0, y0, X, z)
    # Only veto commands, since an excluded port has no fitted twist.
    m.active = np.intersect1d(original, active)
    dropped = np.setdiff1d(original, m.active)
    m.l[dropped] -= m.mass * (m.V[dropped] + np.cross(m.W[dropped], m.lever))
    m.V[dropped] = m.W[dropped] = 0.0
    return {"original": original, "lower": lower, "enabled": m.active}


def trial(args):
    return run(args, screen)


def summary(rows):
    for key in ["original", "enabled"]:
        print(
            key,
            "exact",
            sum(
                set(x["guard"][key]) == set(x["true_order"])
                for x in rows
                if "guard" in x
            ),
            "spurious ports",
            sum(
                len(set(x["guard"][key]) - set(x["true_order"]))
                for x in rows
                if "guard" in x
            ),
            "missing ports",
            sum(
                len(set(x["true_order"]) - set(x["guard"][key]))
                for x in rows
                if "guard" in x
            ),
        )
    print(
        "strict",
        sum(x["strict"] for x in rows),
        "delivered",
        sum(x["delivery"] for x in rows),
        "admitted",
        sum(x["reason"] == "go" for x in rows),
        "ordered",
        sum(x.get("ordered", False) for x in rows),
        "all types",
        sum(x.get("adapted", {}).get("all_types", False) for x in rows),
        "max passive excursion",
        max(x.get("parked", 0) for x in rows),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("destination", nargs="?", type=Path)
    dest = p.parse_args().destination
    if dest:
        dest.mkdir(parents=True, exist_ok=False)
        cases = [(131000 + i, CAP, dest) for i in range(80)]
        with ProcessPoolExecutor(4) as pool:
            rows = list(pool.map(trial, cases))
        (dest / "guard.json").write_text(
            json.dumps(rows, indent=1, allow_nan=False) + "\n"
        )
    else:
        rows = json.loads(Path(__file__).with_suffix(".json").read_text())
    summary(rows)
