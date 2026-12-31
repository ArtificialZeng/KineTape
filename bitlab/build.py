"""Offline synthesis for bitlab. Run from the repository root with -m bitlab.build."""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

from .check import ROOT


def library():
    """Per tick, retain the widest gap giving each nonconstant split up to inversion."""
    with np.load(ROOT / "results/shared_speeds.npz") as bundle:
        v = bundle["following"].reshape(8, 9, 96, 8)
    for t in range(96):
        a = v[:, :, t]
        levels = np.unique(a)
        kept = {}
        for j in np.flatnonzero(np.diff(levels) >= 0.010):
            theta = float((levels[j] + levels[j + 1]) / 2)
            clearance = float((levels[j + 1] - levels[j]) / 2)
            local = (a > theta).sum(-1)
            healthy = local[:, 0].sum()
            counts = np.r_[
                healthy, (healthy + local[:, 1:] - local[:, 0, None]).ravel()
            ]
            for cut in range(counts.min() + 1, counts.max() + 1):
                bits = sum(1 << int(i) for i in np.flatnonzero(counts < cut))
                key = bits if not (bits & 1) else ((1 << 65) - 1) ^ bits
                if key not in kept or kept[key][-1] < clearance:
                    kept[key] = (t, theta, cut, bits, clearance)
        yield from kept.values()


def witness(rows):
    """Find nonnegative hard-pair weights. Exact integer checking is separate."""
    u = np.unique(np.array([r[3] for r in rows], dtype=object))
    a = np.array([[(x >> i) & 1 for i in range(65)] for x in u], dtype=np.int8)
    i, j = np.triu_indices(65, 1)
    separates = (a[:, i] != a[:, j]).astype(float)
    lp = linprog(
        -np.ones(len(i)), A_ub=separates, b_ub=np.ones(len(a)), bounds=(0, None)
    )
    if not lp.success:
        raise RuntimeError(lp.message)
    w = np.rint(lp.x * 1000000).astype(int)
    return [(int(i[s]), int(j[s]), int(w[s])) for s in np.flatnonzero(w)]


def action_witness(rows):
    """Minimize sum of maximum per-slot cuts, subject to unit total weight."""
    i, j = np.triu_indices(65, 1)
    keep = (i % 8 != 0) & (j % 8 != 0) & (i // 8 != j // 8)
    i, j = i[keep], j[keep]
    slots = np.array([t // 4 for t, *_ in rows])[:, None] == np.arange(24)
    a = np.array([[(mask >> h) & 1 for h in range(65)] for _, _, _, mask, _ in rows])
    M = np.c_[(a[:, i] != a[:, j]).astype(float), -slots.astype(float)]
    lp = linprog(
        np.r_[np.zeros(len(i)), np.ones(24)],
        A_ub=M,
        b_ub=np.zeros(len(a)),
        A_eq=np.r_[np.ones(len(i)), np.zeros(24)][None, :],
        b_eq=1,
    )
    if not lp.success:
        raise RuntimeError(lp.message)
    w = np.rint(lp.x[: len(i)] * 1000000).astype(int)
    return [(int(i[s]), int(j[s]), int(w[s])) for s in np.flatnonzero(w)]


def build(dest):
    dest.mkdir(exist_ok=True, parents=True)
    rows = list(library())
    (dest / "queries.json").write_text(
        json.dumps([x[:3] for x in rows], separators=(",", ":")) + "\n"
    )
    (dest / "weights.json").write_text(json.dumps(witness(rows)))
    (dest / "lane-weights.json").write_text(json.dumps(action_witness(rows)))
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        with (root / "questions").open("w") as f:
            for t, theta, k, mask, _ in rows:
                print(t // 4, mask % 2**64, mask >> 64, file=f)
        exe = root / "solve"
        subprocess.run(
            [
                "c++",
                "-O3",
                "-std=c++17",
                str(Path(__file__).with_name("search.cpp")),
                "-o",
                exe,
            ],
            check=True,
        )
        for e in range(4):
            subprocess.run(
                [exe, root / "questions", str(e), dest / f"policy-{e}.json"], check=True
            )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("dest", type=Path)
    build(p.parse_args().dest)
