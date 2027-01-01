"""Frozen forward-dynamics protocol. Truth is private to this evaluator."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .algebra import moving
from .policy import encounter, transport
from .rig import Drive, Machine
from .tree import related

TRIALS = [(241900 + i, 6 + i % 5, "standard") for i in range(100)] + [
    (242900 + i, 6 + i % 5, "stress") for i in range(40)
]


def align(P, W, up, p, w):
    """One orthogonal change of coordinates fixed at home. Spin is axial."""
    choices = []
    for parity in (1.0, -1.0):
        U, _, V = np.linalg.svd(
            P.T @ p + 0.04 * parity * W.T @ w + np.outer(up, [0.0, 0.0, 1.0])
        )
        O = U @ np.diag([1.0, 1.0, parity * np.linalg.det(U @ V)]) @ V
        pe = np.linalg.norm(P @ O - p, axis=1)
        we = np.linalg.norm(W @ O * parity - w, axis=1)
        cost = pe @ pe + 0.04 * we @ we + np.linalg.norm(up @ O - [0.0, 0.0, 1.0]) ** 2
        choices.append((cost, O, pe, we))
    return min(choices, key=lambda x: x[0])[1:]


def geometry(r, model, queries, truth):
    if model is None:
        return None
    a = model.order
    w = r.W[a]
    p = r.V[a] + np.cross(w, r.home)
    O, pe, we = align(model.P, model.W, model.up, p, w)
    pos = []
    rot = []
    for q, (p0, U0) in zip(queries, truth, strict=True):
        shift, R = moving(model, q[a])
        pos.append(np.linalg.norm(r.home + shift @ O - p0))
        rot.append(Rotation.from_matrix(U0.T @ O.T @ R @ O).magnitude())
    body = r.full.body("load")
    R = Rotation.from_quat(body.iquat, scalar_first=True).as_matrix()
    I = R @ np.diag(body.inertia) @ R.T
    pitch = np.sum(model.P * model.W, axis=1) / np.maximum(
        np.sum(model.W**2, axis=1), 1.0e-12
    )
    kind = np.where(
        np.linalg.norm(model.W, axis=1) < 0.25, 1, np.where(abs(pitch) < 0.02, 2, 3)
    )
    return {
        "max_p": float(pe.max()),
        "max_w": float(we.max()),
        "relative_I": float(np.linalg.norm(O.T @ model.I @ O - I) / np.linalg.norm(I)),
        "correct_kinds": int(sum(kind == r.kind[a])),
        "kinds": kind.tolist(),
        "point_mm": (np.array(pos) * 1000).tolist(),
        "angle_deg": np.rad2deg(rot).tolist(),
        "linear": model.linear,
        "completed": model.rank,
        "ratio": float(model.ratio),
        "mass": float(model.mass),
    }


def run_command(r, drive, start, ref, q, loaded):
    # All potential actions start from the identical loaded state.
    d = Drive(r, 0, 0.0)
    d.couple()
    d.q = drive.q.copy()
    d.v = drive.v.copy()
    hold = []
    points = []
    xyz = []
    for i, (command, ff) in enumerate(transport(ref, q, loaded)):
        d.step(command, ff, 12000.0, 110.0)
        if i >= 1250:
            hold.append(r.score(d.q, start))
        if i % 25 == 24:
            points.append(d.q.copy())
            xyz.append((1000 * (r.pose(d.q)[0] - start[0])).tolist())
    pos, rot, height, lateral = np.max(np.abs(hold), axis=0)
    return {
        "success": bool(pos <= 0.001 and rot <= np.deg2rad(0.5)),
        "mm": float(1000 * pos),
        "deg": float(np.rad2deg(rot)),
        "height_mm": float(1000 * height),
        "lateral_mm": float(1000 * lateral),
        "peak": float(d.peak),
        "path": xyz,
    }, np.stack(points)


def run(args):
    (seed, m, group), folder = args
    r = Machine(seed, m)
    noise = group != "standard"
    modulation = {"fast": 0.0, "mixed": 0.014}.get(group)
    d = Drive(r, seed + 8500, 0.003 if noise else 0.0001)
    sensor = np.random.default_rng(seed + 610000)

    def observe(ref):
        data = d.trace(ref)
        if noise:
            data[:, :2] += (
                sensor.uniform(-1, 1, data[:, :2].shape)
                * np.array([1.0e-6, 1.0e-5])[:, None]
            )
        return data

    actual_start = np.zeros(r.n)

    def attach():
        actual_start[:] = d.q
        d.couple()

    empty, data, c, hist = encounter(r.n, r.goal, observe, attach, modulation)
    commit = hist[-1]["decision"] == "commit"
    p = c.local
    q0 = data[0, 0]
    first = q0 + p["first"]
    commands = {
        "gravity": q0 + p["straight"],
        "first": first,
        "bend": first + p["bend"],
    }
    if c.q is not None:
        commands["proposed"] = c.q
    commands = {k: np.clip(x, -0.5, 0.5) for k, x in commands.items()}
    # Scoring starts here. The controller received neither of these poses.
    start = r.pose(actual_start)
    actual, hidden = related(r.parent), related(p["parent"])
    different = np.argwhere(actual != hidden)
    same_graph = np.array_equal(actual | actual.T, hidden | hidden.T)
    equiv = same_graph and all(r.kind[i] == r.kind[j] == 1 for i, j in different)
    order = p["active"][np.argsort(hidden.sum(axis=0)[p["active"]])]
    tests = np.random.default_rng(seed + 710000).uniform(-0.18, 0.18, (12, r.n))
    truth = [r.pose(q) for q in tests]
    record = {
        "seed": seed,
        "group": group,
        "n": r.n,
        "path": r.path.tolist(),
        "actual": r.parent.tolist(),
        "kind": r.kind.tolist(),
        "height": float(r.goal),
        "mass": float(r.mass),
        "order": order.tolist(),
        "inferred": p["parent"].tolist(),
        "exact": bool(len(different) == 0),
        "equiv": bool(equiv),
        "support": bool(set(p["active"]) == set(r.path)),
        "history": hist,
        "commit": commit,
        "apparent": float(p["mass"]),
        "modes": p["rank"],
        "peak_probe": float(d.peak),
    }
    ctr = c.controls if c.controls else (None, None)
    record["geometry"] = {
        key: geometry(r, x, tests, truth)
        for key, x in zip(["projected", "raw", "cold"], (c.model, *ctr), strict=True)
    }
    record["actions"] = {}
    ref = data[-1, 0] + 0.001 * data[-1, 1]
    logs = {"empty": empty, "loaded": data, "queries": tests, "start": actual_start}
    for key, q in commands.items():
        result, samples = run_command(r, d, start, ref, q, c.jet)
        record["actions"][key] = result
        logs["command_" + key] = q
        logs["trajectory_" + key] = samples
    record["passed"] = bool(commit and record["actions"]["proposed"]["success"])
    stem = str(seed)
    if modulation is not None:
        stem = f"{group}-{seed}"
        record["rms_excursion"] = float(np.sqrt(np.mean(data[:, 0] ** 2)))
        record["rms_effort"] = float(np.sqrt(np.mean(data[:, 2] ** 2)))
    if folder:
        np.savez_compressed(Path(folder) / f"{stem}.npz", **logs)
    return record


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--paired", action="store_true")
    args = parser.parse_args()
    trials = (
        [(246700 + i, 6 + i % 5, arm) for i in range(40) for arm in ["fast", "mixed"]]
        if args.paired
        else TRIALS
    )
    args.path.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        it = pool.map(run, [(case, args.path) for case in trials])
        with (args.path / "scores.jsonl").open("w") as f:
            for row in it:
                print(json.dumps(row, allow_nan=False), file=f, flush=True)
    records = [
        json.loads(line)
        for line in (args.path / "scores.jsonl").read_text().splitlines()
    ]
    (args.path / "scores.json").write_text(json.dumps(records, allow_nan=False) + "\n")
