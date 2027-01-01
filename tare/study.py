"""Paired hidden events. Oracle values below are never passed to decide()."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from plumb.study import geometry

from .coeff import fit
from .goal import LEAD
from .policy import decide, execute, inspect, next_move
from .score import assess, objective
from .sense import wave
from .world import Stream

TRIALS = [(327400 + i, 6 + i % 5) for i in range(100)]


def launch(seed, axes, mode, save):
    s = Stream(seed, axes, mode)
    first = []

    def observe(ref):
        y = s.observe(ref)
        if len(ref) == 1770 and not first:
            first.append(s.fork())
        return y

    log, t, notes, bridge, data, steps = decide(s.r.n, s.r.goal, observe)
    record = {
        "estimated": t,
        "alarm": len(log) if t is not None else None,
        "signals": notes,
        "stages": [h for _, h in steps],
        "commit": bool(steps and steps[-1][1]["reason"] == "accept"),
    }
    save[mode + "_probe"] = log
    for i, z in enumerate(data):
        save[mode + "_sweep_" + str(i)] = z
    if bridge is not None:
        save[mode + "_bridge"] = bridge
    save[mode + "_references"] = np.stack(s.commands)
    return s, record, (log, t, data, steps, first)


def move(s, c, ref, save, key):
    if c is None:
        return None
    d = s.fork()
    command = c[2]
    read = execute(d.r.n, d.observe, ref, command)
    states = np.asarray(d.states)
    result = assess(d, states[-200:])
    save[key + "_command"] = command
    save[key + "_states"] = states
    if key == "final":
        save[key + "_readings"] = read
    return result


def forecasts(r, f, seed):
    queries = np.random.default_rng(seed + 94000).uniform(-0.18, 0.18, (12, r.n))
    g = geometry(r, f, queries, [r.pose(q) for q in queries])
    g["all_12"] = bool(max(g["point_mm"]) <= 1.0 and max(g["angle_deg"]) <= 0.5)
    return g


def study(seed, axes, folder):
    save = {}
    s, load, records = launch(seed, axes, "load", save)
    twin, pull, _ = launch(seed, axes, "pull", save)
    r = s.r
    row = {
        "seed": seed,
        "axes": axes,
        "n": r.n,
        "event": s.time,
        "load": load,
        "pull": pull,
        "height": float(r.goal),
        "mass": float(r.mass),
        "path": r.path.tolist(),
        "parent": r.parent.tolist(),
        "kind": r.kind.tolist(),
    }
    assert np.array_equal(save["load_probe"][: s.time], save["pull_probe"][: s.time])
    if load["alarm"] is not None and load["alarm"] <= s.time:
        row.update(
            premature=True,
            final=None,
            delivered=False,
            pair_pass=False,
            strict_pair=False,
        )
        if folder:
            np.savez_compressed(Path(folder) / f"{seed}.npz", **save)
        return row
    assert np.array_equal(s.start, twin.start)
    assert np.array_equal(s.velocity, twin.velocity)
    assert np.array_equal(s.fp, twin.fp)
    save["pull_probe"] = save["pull_probe"][s.time :]
    save["pull_references"] = save["pull_references"][s.time :]
    save["switch_q"] = s.start
    save["switch_v"] = s.velocity
    end, R, v = objective(s)
    start, R0 = r.pose(s.start)
    row["v"] = v.tolist()
    row["motion_mm"] = (1000 * (end - start)).tolist()
    row["tilt_deg"] = float(np.rad2deg(Rotation.from_matrix(R @ R0.T).magnitude()))
    row["shear_mm"] = float(1000 * LEAD * np.linalg.norm(v[:2]))
    row["weight_norm"] = float(np.linalg.norm(s.fp))
    row["tare_residual"] = float(np.linalg.norm(s.bias))
    row["probe_peak"] = float(s.drive.peak)
    log, t, data, steps, forks = records
    final = None
    if t is not None:
        first = forks[0]
        c, _note = steps[0]
        start_obs, vel_obs = log[t, :2]
        last = steps[-1][0]
        ref = data[-1][-1, 0]
        final = move(s, last, ref, save, "final")
        if last is not None:
            f, parent, _q, _ = last
            row["identified"] = {
                "order": f.order.tolist(),
                "parent": parent.tolist(),
                "support": set(f.order) == set(r.path),
                "exact": np.array_equal(parent, r.parent),
                "geometry": forecasts(r, f, seed),
            }
            save.update(W=f.W, P=f.P, up=f.up, inertia=f.I, order=f.order)
        if len(steps) == 1:
            row["early_forced"] = final
        else:
            row["early_forced"] = move(first, c, data[0][-1, 0], save, "early")
            # Identical history through the decision to request a second sweep.
            alt = first.fork()
            ref2, ratio = next_move(wave(r.n)[1770:], c, start_obs, targeted=False)
            y = alt.observe(ref2)
            other, check = inspect(
                fit(log[: min(t, 3540)]),
                np.vstack([data[0], y]),
                start_obs,
                vel_obs,
                r.goal,
            )
            row["fixed"] = {
                "stage": check,
                "ratio": ratio,
                "result": move(alt, other, y[-1, 0], save, "fixed"),
            }
            save["fixed_sweep"] = y
        # Additional empty history in an otherwise identical first decision.
        full, diag = inspect(fit(log[:t]), data[0], start_obs, vel_obs, r.goal)
        row["all_free"] = {
            "stage": diag,
            "result": move(first, full, data[0][-1, 0], save, "all_free"),
        }
    row["final"] = final
    row["delivered"] = bool(load["commit"] and final and final["ok"])
    row["pair_pass"] = bool(row["delivered"] and not pull["commit"])
    row["strict_pair"] = bool(
        row["pair_pass"] and pull["estimated"] is None and t == s.time
    )
    if folder:
        np.savez_compressed(Path(folder) / f"{seed}.npz", **save)
    return row


def trial(args):
    return study(*args)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    args.path.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.jobs) as pool:
        work = pool.map(trial, [(s, n, args.path) for s, n in TRIALS])
        with (args.path / "scores.jsonl").open("w") as out:
            for row in work:
                print(json.dumps(row, allow_nan=False), file=out, flush=True)
    scores = [
        json.loads(x) for x in (args.path / "scores.jsonl").read_text().splitlines()
    ]
    (args.path / "scores.json").write_text(json.dumps(scores, allow_nan=False) + "\n")
