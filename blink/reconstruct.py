"""Recreate a full held-out trial from the goal, requested rotations and read times."""

import argparse
from pathlib import Path

import numpy as np

from .policy import run
from .select import complete


def reconstruct(goal, times, kinds, poses, repeat=False):
    sent = []
    stream = iter(zip(times, kinds, poses, strict=True))

    def read(tag):
        n, label, Q = next(stream)
        if n != len(sent) or tag != label:
            raise ValueError("Observation history differs")
        return Q

    columns, nodes = run(6, goal, sent.extend, read)
    extra = {}
    if len(nodes) == 5:
        extra = complete(goal, columns, nodes[-1], sent.extend, read, repeat)
    if next(stream, None) is not None:
        raise ValueError("Unconsumed readings")
    return np.array(sent), extra


def check(file, kind, method):
    start = kind + "_"
    end = start + method + "_"
    with np.load(file, allow_pickle=False) as z:
        fields = []
        for item in ("times", "kinds", "reads"):
            x, y = z[start + item], z[end + item]
            fields.append(np.concatenate((x, y)) if y.size else x)
        sent, log = reconstruct(z[start + "goal"], *fields, method == "repeat")
        commands = np.vstack(
            [z[start + "commands"], z[end + "commands"].reshape(-1, 2)]
        )
        np.testing.assert_allclose(sent, commands, atol=1e-8, rtol=1e-9)
    return sent, log


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("file", type=Path)
    p.add_argument("--kind", choices=["irregular", "partial"], default="irregular")
    p.add_argument("--method", choices=["choose", "repeat"], default="choose")
    p.add_argument("--save", type=Path)
    a = p.parse_args()
    cmd, details = check(a.file, a.kind, a.method)
    if a.save:
        np.save(a.save, cmd)
    print(len(cmd), "strokes", details)
