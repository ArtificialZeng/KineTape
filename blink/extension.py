"""One new attitude reading. Compare two ways of correcting the remaining rotation."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .plant import Flight, attack, body
from .policy import angle, run
from .trim import refine

HERE = Path(__file__).parent


def irregular(seed):
    _, r, d, gains, goal, _ = body(seed)
    rng = np.random.default_rng(seed + 65536)
    while True:
        W = rng.normal(size=(6, 3))
        W /= np.linalg.norm(W, axis=1)[:, None]
        if np.max(abs(W @ W.T - np.eye(6))) < 0.86:
            return W, r, d, gains, goal, -0.2 * gains[:, None] * W / (d * (r + 6))


def flight(seed, kind):
    noise = 0.0002 if kind != "unequal" else 1e-6
    offset = {"noisy": 0.0, "unequal": 0.03, "mixed": 0.1, "irregular": 0.1}[kind]
    c = irregular(seed) if kind == "irregular" else body(seed)
    return Flight(seed, c, attack(seed, "four", c), offset=offset, noise=noise)


def trial(seed, kind, original, raw, out):
    f = flight(seed, kind)
    c = f.config
    stem = kind + "_"
    if original is None:
        C, nodes = run(6, c[4], f.send, f.read)
        W, r, d, gains, goal, _ = c
        items = {
            "axes": W,
            "base": r,
            "damping": d,
            "gains": gains,
            "goal": goal,
            "commands": f.commands,
            "states": f.history,
            "cuts": f.cuts,
            "hold": f.hold,
            "columns": C,
            "times": [t for _, t, _ in f.readings],
            "reads": [Q for _, _, Q in f.readings],
            "kinds": [k for k, _, _ in f.readings],
        }
        for k, v in items.items():
            out[stem + k] = np.array(v)
    else:
        nodes = original[kind]["nodes"]
        C = raw[stem + "columns"]
        f.commands = raw[stem + "commands"].tolist()
        f.state = raw[stem + "states"][-1].copy()
        f.hold = raw[stem + "hold"].copy()
        np.testing.assert_array_equal(f.cuts, raw[stem + "cuts"])
        for _ in raw[stem + "reads"]:
            f.rng.normal(size=3)
    mid = 0
    for j, t in enumerate(f.cuts):
        if t < len(f.commands) * f.steps and t % f.steps < f.on:
            k, u = f.commands[int(t) // f.steps]
            mid += int(j == k and abs(u) > 1e-10)
    base = f.metrics()
    if original is not None:
        assert base["degrees"] == original[kind]["degrees"]
    data = {
        "nodes": nodes,
        "midpulse": mid,
        "before": base["degrees"],
        "pass_before": base["success"],
        "initial": len(f.commands),
    }
    if len(nodes) == 5:
        Q = f.read("residual")
        out[stem + "extra"] = Q
        data["observed"] = angle(Q.T @ c[4])
    for method in ("short", "long"):
        cmd = (
            refine(c[4], C, nodes[-1], Q, method == "short") if len(nodes) == 5 else []
        )
        if cmd:
            branch = flight(seed, kind)
            branch.state = f.state.copy()
            branch.commands = f.commands.copy()
            branch.send(cmd)
            result = branch.metrics()
            out[stem + method + "_states"] = np.array(branch.history[1:])
            out[stem + method + "_hold"] = branch.hold
        else:
            result = base
        out[stem + method + "_commands"] = np.array(cmd).reshape(-1, 2)
        data[method] = {
            k: result[k] for k in ["degrees", "success", "rate", "closure", "cuts"]
        }
        data[method]["extra"] = len(cmd)
        data[method]["effort"] = float(sum(v * v for _, v in cmd))
    return data


def case(args):
    seed, original, path, folder = args
    archive = {}
    row = {"seed": seed}
    raw = None
    if original is not None:
        raw = np.load(path / f"{seed}.npz", allow_pickle=False)
    for kind in (
        ("noisy", "unequal") if original is not None else ("mixed", "irregular")
    ):
        try:
            row[kind] = trial(seed, kind, original, raw, archive)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            row[kind] = {"invalid": str(exc)}
    if raw is not None:
        raw.close()
    np.savez_compressed(folder / f"{seed}.npz", **archive)
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument("records", type=Path)
    p.add_argument("--jobs", type=int, default=1)
    a = p.parse_args()
    output = a.records / "trim"
    output.mkdir(exist_ok=True)
    old = json.loads((HERE / "scores.json").read_text())
    tasks = [(i, None, a.records, output) for i in range(2412000, 2412048)]
    tasks.extend((r["seed"], r, a.records, output) for r in old)
    rows = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for z in pool.map(case, tasks):
            rows.append(z)
            if len(rows) % 16 == 0:
                print(len(rows), flush=True)
    (HERE / "extra.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
