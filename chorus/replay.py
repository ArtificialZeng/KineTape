"""Replay a shared plan from the pre-action measurements only."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .plan import design, prepare


def replay(prefix, goal, closed):
    start, _ = prepare(prefix, goal)
    p, x, _, info = design(start, closed)
    return p.command(x), info


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("file", type=Path)
    parser.add_argument("--save", type=Path)
    a = parser.parse_args()
    with np.load(a.file, allow_pickle=False) as record:
        prefix = {k: record[k] for k in ("survey", "approach")}
        closed = len(prefix["approach"]) == 220
        path = Path(__file__).with_name("fresh.json" if closed else "matched.json")
        goal = next(
            r["goal"]
            for r in json.loads(path.read_text())
            if r["seed"] == int(a.file.stem)
        )
        tape, info = replay(prefix, Rotation.from_rotvec(goal).as_matrix(), closed)
        if a.save:
            np.save(a.save, tape)
        print(
            "Rollouts",
            info["calls"],
            "predicted worst sampled error",
            info["predicted"],
        )
        np.testing.assert_allclose(
            record["blind_command"], tape, rtol=1.0e-4, atol=3.0e-5
        )
