"""Replay released streams without a physics engine. Ignore evaluator coordinates."""

import argparse
import json
from pathlib import Path

import numpy as np

from .body import choose, empty, mounted
from .geometry import fit_lines, load
from .policy import policy, probe


def replay(file):
    seed = int(file.stem)
    with np.load(file, allow_pickle=False) as f:
        splits = f["ends"][:-1]
        u, q, R, a, m = [np.split(f[k], splits) for k in ("u", "q", "att", "a", "mode")]
    stream = iter(zip(u, q, R, a, m, strict=True))
    parent = Path(__file__).parent

    def read(mode, cmd):
        issued, y, z, v, kind = next(stream)
        assert np.all(kind == mode)
        np.testing.assert_allclose(cmd, issued, rtol=1.0e-6, atol=1.0e-7)
        return y, z, v

    if m[1][0] == -1:
        pins = [read(-1, mounted(6)) for _ in range(2)]
        free = read(0, empty(6))
        raw = read(2, probe(6)[:835])
        rec = choose(free)
        if rec is None:
            return "empty"
        model, bias, _ = rec
        results = []
        for pin in pins:
            e = load(model, fit_lines(model, free, pin), raw, bias)[0]
            results.append([float(e[1]), e[2]])
        assert next(stream, None) is None
        return results
    # Only the goal, never the simulator's truth, enters the controller.
    goal = next(
        x["goal"]
        for x in json.loads((parent / "scores.json").read_text())
        if x["seed"] == seed
    )
    mode = 0

    def pickup():
        nonlocal mode
        mode = 2

    state, _, _, est, _, trace = policy(
        6, np.asarray(goal), lambda u: read(-1, u), lambda u: read(mode, u), pickup
    )
    assert next(stream, None) is None
    return state, float(est[1]) if est else None, est[2] if est else None, len(trace)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("file", type=Path, nargs="+")
    for file in parser.parse_args().file:
        print(file.name, replay(file))
