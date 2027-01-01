"""Rebuild the actions from the goal and sparse attitudes, with no simulator imports."""

import argparse
import json
from pathlib import Path

import numpy as np

from .control import run
from .report import read
from .solo import solo


def one(goal, n, observations):
    it = iter(observations)
    requests = []

    def execute(j, k, xs, tag):
        requests.append([j, k, xs, tag])
        return next(it)

    info = solo(goal, n, execute)
    if next(it, None) is not None:
        raise ValueError("Unused observation")
    return info, requests


def multiple(goal, n, observations, policy):
    it = iter(observations)
    commands, readings = [], []

    def send(word, tag):
        commands.extend(word)

    def observe(tag):
        readings.append([tag, len(commands)])
        return next(it)

    info = run(goal, send, observe, policy, budget=4 * n - 2, n=n)
    if next(it, None) is not None:
        raise ValueError("Unused observation")
    return info, commands, readings


def replay(file, arm):
    with np.load(file, allow_pickle=False) as z:
        seed = int(file.stem)
        if "observations" in z:
            name, n = ("twin", 2) if seed >= 2432000 else ("single", 6)
            info, moves = one(z["goal"], n, z["observations"])
            row = next(r for r in read(name) if r["seed"] == seed)
            for (j, k, xs, t), (a, b, ys, u, *_) in zip(
                moves, row["moves"], strict=True
            ):
                if (j, k, t) != (a, b, u):
                    raise ValueError("Different request")
                np.testing.assert_allclose(xs, ys, atol=1e-8, rtol=1e-8)
            return info["status"], moves
        n = (seed - 2420000) // 1000
        policy = {"pairs": "search", "clock_pairs": "search", "scale": "scale"}.get(
            arm, "infer"
        )
        info, moves, points = multiple(z["goal"], n, z[arm + "_observations"], policy)
        if points != [
            list(x) for x in zip(z[arm + "_tags"], z[arm + "_points"], strict=True)
        ]:
            raise ValueError("Different request")
        np.testing.assert_allclose(moves, z[arm + "_commands"], atol=1e-8, rtol=1e-8)
        return info["status"], moves


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("file", type=Path)
    p.add_argument("--arm", default="late")
    p.add_argument("--save", type=Path)
    args = p.parse_args()
    status, moves = replay(args.file, args.arm)
    print(status, len(moves), "requests (solo) or strokes (pair)")
    if args.save:
        args.save.write_text(json.dumps(moves, indent=2) + "\n")
