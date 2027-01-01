"""One continuous flight per intervention. Record decisions separately from private truth."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .plant import Flight, attack, body
from .policy import angle, run

HERE = Path(__file__).parent
ARMS = {
    "four": ("four", "merge", 0.0, 1e-6),
    "ignore": ("four", "ignore", 0.0, 1e-6),
    "single": ("four", "single", 0.0, 1e-6),
    "random": ("random", "merge", 0.0, 1e-6),
    "prefix": ("prefix", "merge", 0.0, 1e-6),
    "clean": ("clean", "merge", 0.0, 1e-6),
    "noisy": ("four", "merge", 0.0, 0.0002),
    "unequal": ("four", "merge", 0.03, 1e-6),
}


def execute(seed, config, name, archive):
    kind, mode, offset, noise = ARMS[name]
    f = Flight(seed, config, attack(seed, kind, config), offset=offset, noise=noise)
    cols, nodes = run(6, config[4], f.send, f.read, mode=mode)
    result = f.metrics()
    records = {
        "commands": f.commands,
        "states": f.history,
        "reads": [v for _, _, v in f.readings],
        "times": [k for _, k, _ in f.readings],
        "kinds": [t for t, _, _ in f.readings],
        "cuts": f.cuts,
        "columns": cols,
        "hold": f.hold,
    }
    for k, v in records.items():
        archive[name + "_" + k] = np.array(v)
    engaged = []
    for j, s in enumerate(f.cuts):
        if s < len(f.commands) * f.steps and s % f.steps < f.on:
            port, value = f.commands[int(s) // f.steps]
            if port == j and abs(value) > 1e-10:
                engaged.append(j)
    result["midpulse"] = len(engaged)
    result["nodes"] = nodes
    keep = (f.cuts >= len(f.commands) * f.steps) & (np.linalg.norm(cols, axis=1) > 0)
    result["error"] = float(
        np.linalg.norm(cols[keep] - config[-1][keep], axis=1).max(initial=0)
    )
    return result


def case(args):
    seed, out = args
    config = body(seed)
    W, r, d, gains, goal, true = config
    archive = {
        "axes": W,
        "base": r,
        "damping": d,
        "gains": gains,
        "goal": goal,
        "truth": true,
    }
    row = {"seed": seed, "target": angle(goal)}
    for name in ARMS:
        try:
            row[name] = execute(seed, config, name, archive)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            row[name] = {"invalid": str(exc), "success": False}
    np.savez_compressed(out / f"{seed}.npz", **archive)
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--jobs", default=1, type=int)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(
            case, [(seed, args.out) for seed in range(2411000, 2411064)]
        ):
            rows.append(result)
            if len(rows) % 8 == 0:
                print(len(rows), flush=True)
    (HERE / "scores.json").write_text(
        json.dumps(rows, allow_nan=False, separators=(",", ":")) + "\n"
    )


if __name__ == "__main__":
    main()
