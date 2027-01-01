"""Replay the chronological attitude stream. Hidden simulator fields are unused."""

import argparse
from pathlib import Path

import numpy as np

from .policy import run


def replay(goal, readings, times, kinds, mode):
    seq = iter(zip(readings, times, kinds, strict=True))
    word = []

    def read(kind):
        Q, t, k = next(seq)
        if t != len(word) or k != kind:
            raise ValueError("Different observation request")
        return Q

    columns, blocks = run(6, goal, word.extend, read, mode=mode)
    if next(seq, None) is not None:
        raise ValueError("Skipped reading")
    return np.array(word), columns, blocks


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("record", type=Path)
    p.add_argument("--arm", default="four")
    p.add_argument("--save", type=Path)
    args = p.parse_args()
    stem = args.arm + "_"
    mode = args.arm if args.arm in ("single", "ignore") else "merge"
    with np.load(args.record, allow_pickle=False) as r:
        cmd, C, blocks = replay(
            r["goal"], r[stem + "reads"], r[stem + "times"], r[stem + "kinds"], mode
        )
        np.testing.assert_allclose(cmd, r[stem + "commands"], rtol=1e-9, atol=1e-9)
        np.testing.assert_allclose(C, r[stem + "columns"], rtol=1e-9, atol=1e-9)
        if args.save:
            np.save(args.save, cmd)
        print(
            len(cmd),
            "commands from",
            len(r[stem + "reads"]),
            "snapshots in",
            len(blocks),
            "blocks",
        )
