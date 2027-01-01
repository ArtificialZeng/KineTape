"""Paired simulator and scorer. Keep all evaluator-only signals here."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from .plant import Carriage
from .policy import carry, observe, start

GROUPS = [("tip", 2371000, 128), ("tree", 2372000, 48), ("loose", 2373000, 64)]
ARMS = ["aimed", "random", "direct"]


def rms(a):
    return np.sqrt(np.mean(np.sum(a * a, axis=1))) * 1.0e3


def matrix(entry):
    return np.column_stack(entry[1:])


def hold(r):
    r.act(np.tile(r.command, (101, 1)))
    return np.linalg.norm(r.positions[-1] - r.goal, axis=1) * 1000


def evaluate(r, prefix, arm, files):
    # Score a separate continuation only at the first rejected point forecast.
    alternative = []
    final = []

    def audit(k, row, y, s):
        row["actual"] = r.positions[-1][-1]
        row["error_mm"] = np.linalg.norm(y[-1] - row["actual"]) * 1000
        row["slide_error_mm"] = np.linalg.norm(s[-1] - r.slides[-1][-1]) * 1000
        if row["plain"] and not row["stop"] and not alternative:
            alt = deepcopy(r)
            alternative.append((k, hold(alt)))
            files[arm + "_alternative"] = alt.positions[-1]
        final[:] = [y, s]

    state, trace = carry(prefix, r.goal.copy(), r.act, arm, audit)
    start_tick = prefix[2].shape[0]
    last = r.clock - r.launch
    dist = hold(r)
    yes = state == "stop"
    first = next((j for j, t in enumerate(trace) if t["plain"]), None)
    other = alternative[0][1] if alternative else dist
    if alternative:
        assert alternative[0][0] == first
    row = {
        "state": state,
        "trace": trace,
        "tick": last,
        "hold_mm": dist.max(),
        "hit": bool(yes and dist.max() <= 1.0),
        "first_plain": first,
        "plain_mm": other.max() if first is not None else None,
        "plain_hit": bool(first is not None and other.max() <= 1.0),
    }
    path = np.vstack(r.positions)
    files[arm + "_truth"] = path
    files[arm + "_slide"] = np.vstack(r.slides)
    files[arm + "_tape"] = np.vstack([matrix(e) for e in r.log[3:]])
    if final:
        files[arm + "_estimate"], files[arm + "_inferred_slide"] = final
    row["travel_mm"] = (
        np.linalg.norm(np.diff(path[:last], axis=0), axis=1).sum() * 1.0e3
    )
    row["post_mm"] = (
        np.linalg.norm(np.diff(path[start_tick - 1 : last], axis=0), axis=1).sum()
        * 1.0e3
    )
    return row


def case(args):
    seed, group, out = args
    r = Carriage(seed, group)
    files = {}
    row = {
        "seed": seed,
        "group": group,
        "parents": r.parent,
        "goal": r.goal,
        "holder": r.holder,
        "theta": r.theta,
        "p": r.p,
        "stiffness": r.K,
        "damping": r.C,
        "directions": r.directions,
        "changes": r.onsets,
    }
    prefix = start(r.n, r.act, r.guide, r.attach)
    for key, entry in zip(("free", "guide", "probe"), r.log):
        files[key] = matrix(entry)
    if prefix is not None:
        rec, cal, _, raw, fit, info = prefix
        y = fit[4]
        s = observe(rec, cal, raw, fit)[4]
        truth = r.positions[0]
        slip = r.slides[0]
        files.update(
            probe_truth=truth,
            probe_slide=slip,
            probe_estimate=y,
            probe_inferred_slide=s,
            probe_linear=info["linear"],
        )
        row["probe"] = {
            "tree": np.array_equal(rec[0][0], r.parent),
            "parents": rec[0][0],
            "holder": fit[1],
            "theta": fit[2],
            "fraction_error": abs(fit[2] - r.theta),
            "identified": bool(fit[1] == r.holder and abs(fit[2] - r.theta) <= 0.01),
            "p": fit[3],
            "p_mm": np.linalg.norm(fit[3] - r.p) * 1000,
            "raw_theta": info["initial_theta"],
            "rms_mm": rms(y - truth),
            "peak_mm": np.linalg.norm(y - truth, axis=1).max() * 1000,
            "linear_mm": rms(info["linear"] - truth),
            "slide_mm": rms(s - slip),
            "size_mm": rms(truth),
            "motion_mm": rms(slip),
            "spread_mm": np.linalg.svd(slip - slip.mean(0), compute_uv=False)
            / np.sqrt(len(slip))
            * 1000,
        }
        if group != "loose":
            for arm in ARMS:
                row[arm] = evaluate(deepcopy(r), prefix, arm, files)
        count = max([len(y)] + [row[arm]["tick"] + 101 for arm in ARMS if arm in row])
        files["internal_force"] = r.force[:count]
    if out is not None:
        np.savez_compressed(out / f"{seed}.npz", **files)
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path)
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
    tasks = [
        (seed, name, args.out)
        for name, first, n in GROUPS
        for seed in range(first, first + n)
    ]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = []
        for row in pool.map(case, tasks):
            rows.append(row)
            if len(rows) % 20 == 0:
                print(len(rows), flush=True)
    Path("orbital/scores.json").write_text(
        json.dumps(
            rows, default=lambda x: x.tolist(), separators=(",", ":"), allow_nan=False
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
