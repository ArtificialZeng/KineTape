"""Score each frozen common tape with seven independent MuJoCo continuations."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from drift.plant import Flight
from drift.study import degrees, vector
from drift.survey import LEG, survey, turns

from .plan import design, prepare

HERE = Path(__file__).parent
FRESH = [("serial", 2401000, 48), ("tree", 2402000, 48)]
FAIL = (ValueError, np.linalg.LinAlgError)


def prefix(r, source):
    if source is not None:
        with np.load(source / f"{r.seed}.npz") as z:
            s = z["survey"]
            v = np.vstack((z["common_slew"], z["healthy_wait_read"]))
            # The old latch on a constant plateau leaves the physical state unchanged.
            r.play(s[:, :6])
            r.play(v[:, :6])
            ref = Rotation.from_rotvec(z["healthy_wait_actual"][0]).as_matrix()
            np.testing.assert_allclose(turns(r.state[4:8]), ref, atol=1.0e-11, rtol=0.0)
    else:
        raw, u = survey(6, r.sites, r.play)
        s = np.column_stack((u, *raw))
        w = np.tile(u[-1], (220, 1))
        v = np.column_stack((w, *r.play(w)))
    return {"survey": s, "approach": v}


def execute(r, files, key, command, closed, virtual=None):
    # Only this routine has access to the masks and hidden dynamics during execution.
    m, d = r.modes[0]
    assert command.shape == (2400 if closed else 600, 6)
    assert np.isfinite(command).all() and np.max(abs(command)) <= 0.85
    files[key + "_command"] = command
    split = len(command) - 100
    poses = []
    angles = []
    start = turns(r.state[4:8])
    for j in range(-1, 6):
        effective = command.copy()
        if j >= 0:
            effective[:, j] = r.command[j]
        x, _ = rollout(m, d, r.state.copy(), effective)
        tape = np.vstack((r.state, x[0]))
        if not np.allclose(np.diff(tape[:, 0]), 0.002, atol=1.0e-11, rtol=0.0):
            raise ValueError("Interrupted physical continuation")
        poses.append(turns(tape[:, 4:8]))
        angles.append(tape[:, 1 + r.idx])
    poses = np.stack(poses)
    angles = np.stack(angles)
    # Pose logs every 20 ms, plus every hold sample.
    ids = np.r_[0:split:10, split : len(command) + 1]
    files[key + "_rotation"] = vector(poses[:, ids].reshape(-1, 3, 3)).reshape(
        7, len(ids), 3
    )
    files[key + "_q"] = angles[:, ids]
    error = degrees((r.goal.T @ poses[:, split:]).reshape(-1, 3, 3)).reshape(7, 101)
    worst = error.max(1)
    drift = np.max(np.abs(angles[:, split:] - angles[:, :1]), axis=(1, 2))
    hit = worst <= 0.25
    if closed:
        hit &= drift <= 0.001
    result = {
        "deg": worst,
        "drift": drift,
        "hits": hit,
        "success": hit.all(),
        "turns": vector(start.T @ poses[:, -1]),
        "variation": np.abs(np.diff(np.vstack([r.command, command]), axis=0)).sum(),
        "jump": np.abs(np.diff(np.vstack([r.command, command]), axis=0)).max(),
    }
    if virtual is not None:
        F = start @ np.stack([t[1] for t in virtual])
        files[key + "_forecast"] = vector(F[:, ids].reshape(-1, 3, 3)).reshape(
            len(F), len(ids), 3
        )
        err = F.transpose(0, 1, 3, 2) @ poses[: len(F)]
        result["model_error"] = (
            degrees(err.reshape(-1, 3, 3)).reshape(len(F), -1)[:, split:].max(1)
        )
    return result


def case(args):
    seed, group, source, out = args
    closed = source is None
    r = Flight(seed, group == "serial", "normal")
    files = prefix(r, source)
    s = files["survey"]
    scan = [
        degrees(T.T @ turns(s[stop - 50 : stop, 12:16])).max()
        for stop, T in zip(range(LEG, 3 * LEG + 1, LEG), r.sites)
    ]
    row = {
        "seed": seed,
        "group": group,
        "closed": closed,
        "survey": scan,
        "goal": vector(r.goal),
        "sites": vector(r.sites),
        "parent": r.parent,
        "start": vector(turns(r.state[4:8])),
        "gap": degrees(r.goal.T @ turns(r.state[4:8])),
    }

    def save():
        np.savez_compressed(out / f"{seed}.npz", **files)
        return row

    try:
        start, tree = prepare(files, r.goal.copy())
    except FAIL as e:
        row["invalid"] = str(e)
        return save()
    row["tree"] = np.array_equal(tree, r.parent)
    plans = {}
    for key in ["blind", "nominal"] if closed else ["blind"]:
        try:
            problem, x, virtual, info = design(start, closed, key == "nominal")
        except FAIL as e:
            row[key] = {"invalid": str(e), "success": False}
            continue
        plans[key] = problem.command(x), virtual, info
        files[key + "_knots"] = x.reshape(-1, 6)
        if key == "blind" and closed:
            plans["reverse"] = problem.command(x.reshape(-1, 6)[::-1].ravel()), None, {}
    # No label, score or trajectory from execution can reach synthesis.
    for key, (command, virtual, info) in plans.items():
        try:
            row[key] = {**execute(r, files, key, command, closed, virtual), **info}
        except FAIL as exc:
            row[key] = {"invalid": str(exc), "success": False}
    return save()


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--drift", type=Path, help="Recovered Drift sample instead of fresh flights"
    )
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(exist_ok=True, parents=True)
    if a.drift:
        old = json.loads((HERE.parent / "drift/scores.json").read_text())
        tasks = [(r["seed"], r["group"], a.drift, a.out) for r in old]
    else:
        tasks = [(j, g, None, a.out) for g, s, n in FRESH for j in range(s, s + n)]
    name = "matched" if a.drift else "fresh"
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = []
        for r in pool.map(case, tasks):
            rows.append(r)
            if len(rows) % 8 == 0:
                print(name, len(rows), flush=True)
    (HERE / (name + ".json")).write_text(
        json.dumps(
            rows, default=lambda v: v.tolist(), allow_nan=False, separators=(",", ":")
        )
        + "\n"
    )


if __name__ == "__main__":
    main()
