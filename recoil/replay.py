"""Replay a saved decision from sensor channels without importing MuJoCo."""

import json
import sys
from pathlib import Path

import numpy as np

from .closure import discover, steer
from .policy import deliver, learn


def replay(file):
    seed = int(file.stem.split("-")[1])
    follow = seed >= 2315000
    path = Path(__file__).with_name("closure.json" if follow else "scores.json")
    row = next(d for d in json.loads(path.read_text()) if d["seed"] == seed)
    identify, act, arms = (
        (discover, steer, ("closure", "drift"))
        if follow
        else (learn, deliver, ("balance", "rigid"))
    )
    with np.load(file, allow_pickle=False) as record:

        def make(prefix):
            # Only encoder, attitude and specific force enter the policy.
            u, q, att, a = [record[prefix + key] for key in ("u", "q", "att", "a")]
            i = 0

            def move(cmd):
                nonlocal i
                np.testing.assert_allclose(cmd, u[i], atol=2.0e-7)
                i += 1
                return q[i - 1], att[i - 1], a[i - 1]

            return move, lambda: i == len(u)

        move, done = make("")
        m = identify(6, move, lambda: None)
        assert done()
        if "estimate" not in row:
            assert m["status"] == "mass"
            return "withheld"
        for k, v in row["estimate"].items():
            np.testing.assert_allclose(m[k], v, atol=1.0e-9)
        for arm in arms:
            move, done = make(arm + "_")
            d = act(m, np.array(row["goal"]), move, arm == arms[1])
            assert done() and d["status"] == row[arm]["status"]
            np.testing.assert_allclose(
                [t[3] for t in d["trace"]], row[arm]["observed"], atol=1.0e-9
            )
            if follow:
                np.testing.assert_allclose(d["reserve"], row[arm]["reserve"])
        return "matched"


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        print(arg, replay(Path(arg)))
