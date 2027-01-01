"""Matched counterfactuals and matrix audit. No evaluator output reaches the planner."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from orbital.study import matrix

from .audit import reference
from .metric import inertia
from .outage import learn, plan
from .plant import Machine
from .world import build, centers, predict

ARMS = ("full", "powered", "linear")
GROUPS = [
    ("serial", 2381000, 72, 6, 1),
    ("tree", 2382000, 72, 6, 1),
    ("double", 2383000, 48, 7, 2),
]


def degrees(R):
    return np.rad2deg(Rotation.from_matrix(R).magnitude())


def audit(r, learned, files):
    rec, cal, z, drives = learned
    m = r.modes[0][0].body_mass.sum()
    test = np.random.default_rng(91208 + r.seed).uniform(-1.0, 1.0, (20, r.n))
    M = reference(r, test)
    estimate = inertia(rec[0], z, test)
    files.update(configurations=test, metric=M, estimated=estimate)

    def relative(x, y):
        return np.linalg.norm(x - y) / np.linalg.norm(y)

    return {
        "parents": rec[0][0],
        "tree": np.array_equal(rec[0][0], r.parent),
        "coeff": z,
        "omega": cal[2],
        "drives": drives,
        "drive_relative": np.median(
            np.abs(drives[:, :3] * m / r.drives[:, :3] - 1), axis=0
        ),
        "metric_relative": relative(estimate, M),
        "shape_relative": relative(estimate[:, 3:, 3:], M[:, 3:, 3:]),
        "positive": np.linalg.eigvalsh(estimate).min() > 0,
    }


def evaluate(r, learned, mode, solution, files):
    rec, cal, z, drives = learned
    (u, q, R, _), track, calls = solution
    act, T, dx = r.execute(u)
    mismatch = degrees(R.transpose(0, 2, 1) @ T)
    miss = degrees(r.goal.T @ T)
    exp = degrees(r.goal.T @ R)
    D = centers(rec[0], q, R)
    vel = cal[1] + np.cross(cal[2], rec[0][1])
    base = D[0] - D + 0.002 * np.arange(len(D))[:, None] * vel
    eta = miss[500:].max()
    row = {
        "calls": calls,
        "track": track,
        "deg": eta,
        "success": eta <= 0.25,
        "forecast": exp[500:].max(),
        "confident": exp[500:].max() <= 0.12,
        "pred_deg": mismatch.max(),
        "q_peak": np.abs(q - act).max(),
        "base_mm": np.linalg.norm(dx - base, axis=1).max() * 1000,
        "motion": np.abs(act).max(),
    }
    files[mode + "_command"] = u
    files[mode + "_forecast"] = np.column_stack(
        [q, Rotation.from_matrix(R).as_rotvec(), base]
    )
    files[mode + "_actual"] = np.column_stack(
        [act, Rotation.from_matrix(T).as_rotvec(), dx]
    )
    if mode == "full":
        try:
            _, powered, _ = predict(build(rec[0], z, drives), u, omega=cal[2])
            row["unedited_deg"] = degrees(powered.transpose(0, 2, 1) @ T).max()
        except ValueError:
            row["unedited_deg"] = None
    return row


def case(args):
    seed, group, n, count, out = args
    r = Machine(
        seed, n, group == "serial" or (group == "double" and seed % 2 == 0), count
    )
    learned = learn(n, r.play, r.guide)
    files = {k: matrix(item) for k, item in zip(("free", "guide"), r.log)}
    row = {
        "seed": seed,
        "group": group,
        "n": n,
        "dead": r.dead,
        "goal": r.target,
        "parent": r.parent,
        "mass": r.modes[0][0].body_mass.sum(),
        "physical_drives": r.drives,
    }
    if learned:
        # Freeze every action before running a single failure.
        plans = {}
        for mode in ARMS:
            try:
                plans[mode] = plan(learned, r.dead.copy(), r.goal.copy(), mode)
            except (ValueError, np.linalg.LinAlgError) as exc:
                row[mode] = {"failure": str(exc), "success": False}
        r.cut()
        for mode, solution in plans.items():
            row[mode] = evaluate(r, learned, mode, solution, files)
        row["model"] = audit(r, learned, files)
    if out:
        np.savez_compressed(out / f"{seed}.npz", **files)
    return row


def run(fn, tasks, name):
    p = argparse.ArgumentParser()
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = []
        for row in pool.map(fn, [(*task, args.out) for task in tasks]):
            rows.append(row)
            if len(rows) % 24 == 0:
                print(name, len(rows), flush=True)
    Path(f"chord/{name}.json").write_text(
        json.dumps(
            rows, default=lambda v: v.tolist(), allow_nan=False, separators=(",", ":")
        )
        + "\n"
    )


if __name__ == "__main__":
    run(
        case,
        [
            (i, g, n, d)
            for g, start, count, n, d in GROUPS
            for i in range(start, start + count)
        ],
        "scores",
    )
