"""Retrospective reconstruction. Every trial reuses an existing Fulcrum packet."""

import sys
from pathlib import Path

import numpy as np

from fulcrum.score import load
from stranger.batch import dump
from swivel.audit import model

from .infer import coefficients, path, recover


def inspect(d, p):
    off = np.array(d["off"])
    c, M, rms = coefficients(model(d), p["reach_q"], p["reach_u"], d["ports"], off)
    # Even a declined action can have a provisional signed gain estimate.
    read = d["branches"]["aligned"]["reads"][-1]
    gain = np.array(read["gain"])
    chain = off[path(c, gain)]

    def labels(a):
        return np.where(a < 0, -1, off[a]).tolist()

    return {
        "seed": d["seed"],
        "ports": off,
        "c": c,
        "M": M,
        "rms": rms,
        "gain": gain,
        "chain": chain,
        "empty": [labels(a) for a in recover(c, M)],
        "loaded": [labels(a) for a in recover(c, M, gain)],
    }


def evaluate(d, r):
    off = d["off"]
    true = [d["truth"][i] if d["truth"][i] in off else -1 for i in off]
    actual = [d["output"]]
    while d["truth"][actual[-1]] in off:
        actual.append(d["truth"][actual[-1]])
    r.update(
        expected=true,
        actual=actual[::-1],
        carrier=d["path"] == d["order"],
        declined="failure" in d["branches"]["aligned"],
    )


def scan(root):
    rows = []
    for d in load():
        with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
            r = inspect(d, p)
        evaluate(d, r)
        rows.append(r)
    return rows


if __name__ == "__main__":
    print(dump(scan(Path(sys.argv[1]))))
