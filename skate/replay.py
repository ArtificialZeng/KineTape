"""Replay the policy with commands and observations only, without MuJoCo."""

import argparse
from pathlib import Path

import numpy as np

from pivot.policy import policy as pivot

from .changes import recover
from .policy import carry, policy
from .report import arm, read
from .summary import rows


def replay(file, name=None):
    seed = int(file.stem)
    transfer = seed >= 2365000
    row = next(x for x in (rows() if transfer else read()) if x["seed"] == seed)
    if not name:
        name = "cone" if transfer else "adaptive"
    entry = arm(row, name)
    chunks = entry["chunks"][:]
    if "mm" in entry:
        chunks.pop()  # never pass the independent extra hold
    f = np.load(file, allow_pickle=False)
    mode = 0

    def receive(code, u):
        expected, k = chunks.pop(0)
        assert expected == code
        a = f[k]
        np.testing.assert_allclose(a[:, :6], u, atol=1.0e-7, rtol=1.0e-6)
        return a[:, 6:12].copy(), a[:, 12:16].copy(), a[:, 16:].copy()

    def pickup():
        nonlocal mode
        mode = 2

    def play(u):
        return receive(mode, u)

    def guide(u):
        return receive(-1, u)

    goal = np.asarray(row["goal"])
    if name == "pivot":
        state, *_ = pivot(6, goal, guide, play, pickup)
    else:
        state, info = policy(
            6, goal, play, guide, pickup, "prepare" if transfer else name
        )
        if state == "ready":
            model, bias, _ = info["rec"]
            state, _ = carry(
                model,
                info["body"],
                info["spring"],
                info["obs"],
                info["cmd"],
                goal,
                info["V"],
                info["omega"],
                play,
                info,
                bias,
                recover if name == "cone" else True,
            )
        np.testing.assert_allclose(entry["events"], info.get("events", []), atol=1.0e-7)
    assert not chunks and state == entry["state"]
    f.close()
    return state


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("file", type=Path, nargs="+")
    p.add_argument("--arm")
    opt = p.parse_args()
    for file in opt.file:
        print(file.name, replay(file, opt.arm))
