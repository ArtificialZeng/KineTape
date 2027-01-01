"""A matched four-pulse test of local observability after a goal correction."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from skate.policy import spin
from weave.policy import join, profile

from .inverse import solve
from .policy import observe, start, target


def pair(J, B):
    b = B / np.linalg.norm(B)
    _, s, V = np.linalg.svd(J)
    if s[-1] < 1.0e-7:
        return np.zeros((2, J.shape[1]))
    longitudinal = np.linalg.pinv(J) @ b
    longitudinal /= np.linalg.norm(longitudinal)
    r = J.T @ b
    P = np.eye(len(r)) - np.outer(r, r) / (r @ r)
    transverse = np.linalg.svd(J @ P, full_matrices=False)[2][0]
    transverse *= np.sign(transverse[abs(transverse).argmax()])
    # Add the same null direction to the stronger unit pulse to match gain.
    axes = np.stack([longitudinal, transverse])
    lengths = np.linalg.norm(axes @ J.T, axis=1)
    gain = lengths.min() / lengths
    null = V[-1] * np.sign(V[-1, abs(V[-1]).argmax()])
    return gain[:, None] * axes + np.sqrt(np.maximum(0, 1.0 - gain**2))[:, None] * null


def measure(rec, cal, seq):
    raw = join(seq)
    ends = np.cumsum([len(s[0]) for s in seq])
    quiet = [
        j
        for j in ends[1:]
        if np.linalg.norm(spin(raw[1][:j]) - spin(raw[1][: j - 36])) < 0.0006
    ]
    fit, info = solve(rec, cal, raw, quiet)
    return raw, fit, info, observe(rec, cal, raw, fit)


def trial(args):
    from .plant import Carriage

    seed, out = args
    r = Carriage(seed, "tip")
    prefix = start(6, r.act, r.guide, r.attach)
    row = {"seed": seed, "goal": r.goal}
    files = {
        name: np.column_stack(item[1:])
        for name, item in zip(("free", "guide", "probe"), r.log)
    }

    def save():
        if out:
            np.savez_compressed(out / f"{seed}.npz", **files)
        return row

    if prefix is None or not 0.07 < prefix[4][2] < 0.6:
        return save()
    rec, cal, u, raw, fit, _ = prefix
    ob = observe(rec, cal, raw, fit)
    aim, _ = target(rec, raw, fit, ob, r.goal, 1.21)
    seq = [raw, r.act(profile(u[-1], aim, 555))]
    files.update(
        approach=np.column_stack(r.log[-1][1:]), approach_truth=np.vstack(r.positions)
    )
    raw, fit, _, ob = measure(rec, cal, seq)
    if not 0.07 < fit[2] < 0.6:
        return save()
    _, J = target(rec, raw, fit, ob, fit[4][-1], 0.0)
    B = ob[3][-1]
    b = B / np.linalg.norm(B)
    axes = pair(J, B)
    row.update(
        axes=axes,
        J=J,
        radial=b,
        gain_mm=np.linalg.norm(J @ axes.T, axis=0) * 100.0,
        before_mm=np.linalg.norm(fit[4][-1] - r.positions[-1][-1]) * 1000,
    )
    wave = 0.1 * np.sin(np.pi * np.minimum(1.0, np.arange(555) / 240.0)) ** 4
    for name, axis in zip(("along", "across", "still"), [*axes, np.zeros(r.n)]):
        twin = deepcopy(r)
        observed = [twin.act(aim + np.outer(wave, axis)) for _ in range(4)]
        _, estimate, info, _obs = measure(rec, cal, [*seq, *observed])
        truth = np.vstack(twin.positions[-4:])
        y = estimate[4][-len(truth) :]
        delta = (y[-1] - truth[-1]) * 1000.0
        path = np.diff(truth, axis=0) * 1000.0
        row[name] = {
            "mm": np.linalg.norm(delta),
            "radial_mm": abs(delta @ b),
            "travel_mm": np.linalg.norm(path, axis=1).sum(),
            "cross_energy": np.sum(np.cross(path, b) ** 2),
            "sensitivity_mm": info["sensitivity"] * 1000,
        }
        files[name + "_tape"] = np.vstack(
            [np.column_stack(x[1:]) for x in twin.log[-4:]]
        )
        files[name + "_truth"] = truth
        files[name + "_prediction"] = y
    return save()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(
            pool.map(trial, [(seed, args.out) for seed in range(2374000, 2374096)])
        )
    Path("orbital/direction.json").write_text(
        json.dumps(
            rows, default=lambda x: x.tolist(), separators=(",", ":"), allow_nan=False
        )
        + "\n"
    )
