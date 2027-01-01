"""Separate prospective trial with variable, unknown stiffness and damping."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from .blind import HiddenServo
from .policy import execute
from .proprio import encounter, estimate
from .score import assess, objective
from .study import forecasts

TRIALS = [(348200 + i, 6 + i % 5) for i in range(60)]


def branch(s, c, ref, save, name):
    if c is None:
        return None
    copy = s.fork()
    y = execute(s.r.n, copy.read, ref, c[2])
    save[name + "_command"] = c[2]
    save[name + "_states"] = np.array(copy.states)
    if name == "final":
        save["final_qv"] = y
    return assess(copy, copy.states[-200:])


def trial(seed, n, folder):
    save = {}
    row = {"seed": seed, "axes": n}
    inputs = {}
    for mode in ("load", "pull"):
        sim = HiddenServo(seed, n, mode)
        r = sim.r
        a, u, t, signals, bridge, logs, refs, steps = encounter(r.n, r.goal, sim.read)
        started = len(a) if t is not None else None
        row[mode] = {
            "estimated": t,
            "alarm": started,
            "signals": signals,
            "stages": [note for _, note, _, _ in steps],
            "commit": bool(steps and steps[-1][1]["reason"] == "accept"),
        }
        assert a.shape[1] == 2
        save[mode + "_probe"] = a
        save[mode + "_references"] = np.array(sim.commands)
        if logs:
            save[mode + "_bridge"] = bridge
            save[mode + "_sweep"] = np.concatenate(logs)
        inputs[mode] = (sim, a, u, t, logs, refs, steps)
    s, a, u, t, logs, refs, steps = inputs["load"]
    r = s.r
    e = s.time
    row.update(
        event=e,
        n=r.n,
        mass=float(r.mass),
        height=float(r.goal),
        kind=r.kind.tolist(),
        path=r.path.tolist(),
        parent=r.parent.tolist(),
    )
    assert np.array_equal(save["load_probe"][:e], save["pull_probe"][:e])
    save["true_kp"] = s.kp
    save["true_kd"] = s.kd
    final = None
    if row["load"]["alarm"] is not None and row["load"]["alarm"] <= e:
        row["premature"] = True
    else:
        assert np.array_equal(s.start, inputs["pull"][0].start)
        save["pull_probe"] = save["pull_probe"][e:]
        save["pull_references"] = save["pull_references"][e:]
        save["switch_q"] = s.start
        save["switch_v"] = s.velocity
        pos, _U, v = objective(s)
        row["v"] = v.tolist()
        row["motion_mm"] = (1000 * (pos - r.pose(s.start)[0])).tolist()
        if t is not None:
            c, _note, k, mats = steps[-1]
            b, w = np.concatenate(logs), np.concatenate(refs)
            end = min(t, len(b))
            final = branch(s, c, b[-1, 0], save, "final")
            other, check, _ = estimate(
                a[:end], b, u[:end], w, a[t, 0], a[t, 1], r.goal, mats, equal=True
            )
            row["equal"] = {
                "stage": check,
                "result": branch(s, other, b[-1, 0], save, "equal"),
            }
            # Only after both commands are fixed. Relative stiffness and
            # mass-to-stiffness are observable. Kilograms need one calibration.
            anchor = int(np.min(r.path))
            scale = s.kp[anchor] / k[anchor]
            ratio = (k[r.path] * scale) / s.kp[r.path]
            row["anchor"] = anchor
            row["max_ratio_pct"] = float(100 * max(abs(ratio - 1.0)))
            save["effective_k"] = k
            if c is not None:
                f, parent, _q, _ = c
                rescaled = replace(f, mass=f.mass * scale, I=f.I * scale)
                g = forecasts(r, rescaled, seed)
                row["identified"] = {
                    "geometry": g,
                    "support": set(f.order) == set(r.path),
                    "exact": np.array_equal(parent, r.parent),
                    "parent": parent.tolist(),
                    "order": f.order.tolist(),
                    "mass_per_anchor": float(f.mass / k[anchor]),
                    "true_mass_per_anchor": float(r.mass / s.kp[anchor]),
                }
                save.update(
                    W=f.W, P=f.P, up=f.up, I_per_anchor=f.I / k[anchor], order=f.order
                )
    row["final"] = final
    row["delivered"] = bool(row["load"]["commit"] and final and final["ok"])
    row["pair_pass"] = bool(row["delivered"] and not row["pull"]["commit"])
    row["strict_pair"] = bool(
        row["pair_pass"] and t == e and row["pull"]["estimated"] is None
    )
    if folder:
        np.savez_compressed(Path(folder) / f"{seed}.npz", **save)
    return row


def run(args):
    return trial(*args)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    args.path.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        work = pool.map(run, [(s, n, args.path) for s, n in TRIALS])
        with (args.path / "blind.jsonl").open("w") as f:
            for row in work:
                print(json.dumps(row, allow_nan=False), file=f, flush=True)
    records = [
        json.loads(row) for row in (args.path / "blind.jsonl").read_text().splitlines()
    ]
    (args.path / "blind.json").write_text(json.dumps(records, allow_nan=False) + "\n")
