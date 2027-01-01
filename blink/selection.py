"""Paired continuation from a common trajectory. No new cuts after the terminal reading."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .extension import irregular
from .plant import Flight, attack
from .policy import run
from .select import complete

HERE = Path(__file__).parent


def scene(seed, kind):
    c = irregular(seed)
    if kind == "partial":
        rng = np.random.default_rng(seed + 74518)
        cuts = np.full(6, np.inf)
        size = int(rng.integers(1, 4))
        cuts[rng.choice(6, size, replace=False)] = rng.uniform(0, 70, size)
    else:
        cuts = attack(seed, "four", c)
    return Flight(seed, c, cuts, offset=0.1, noise=0.0002)


def trial(seed, kind, source, out):
    stem = kind + "_"
    f = scene(seed, kind)
    if source is None:
        cols, nodes = run(6, f.config[4], f.send, f.read)
        W, r, d, gains, goal, _ = f.config
        items = {
            "axes": W,
            "base": r,
            "damping": d,
            "gains": gains,
            "goal": goal,
            "commands": f.commands,
            "states": f.history,
            "hold": f.hold,
            "columns": cols,
            "cuts": f.cuts,
            "reads": [x for _, _, x in f.readings],
            "kinds": [k for k, _, _ in f.readings],
            "times": [j for _, j, _ in f.readings],
        }
        for k, v in items.items():
            out[stem + k] = np.array(v)
    else:
        nodes = source[0][kind]["nodes"]
        z = source[1]
        f.state = z[stem + "states"][-1].copy()
        f.commands = z[stem + "commands"].tolist()
        f.hold = z[stem + "hold"].copy()
        cols = z[stem + "columns"]
        np.testing.assert_array_equal(f.cuts, z[stem + "cuts"])
        for _ in z[stem + "reads"]:
            f.rng.normal(size=3)
    base = f.metrics()
    n = len(f.commands)
    mid = 0
    for j, t in enumerate(f.cuts):
        if t < n * f.steps and t % f.steps < f.on:
            k, u = f.commands[int(t) // f.steps]
            mid += int(j == k and abs(u) > 1e-10)
    row = {
        "before": base["degrees"],
        "passed": base["success"],
        "slots": n,
        "nodes": nodes,
        "midpulse": mid,
        "cuts": base["cuts"],
    }
    for tag in ("choose", "repeat"):
        b = scene(seed, kind)
        b.state = f.state.copy()
        b.hold = f.hold.copy()
        b.commands = f.commands.copy()
        b.rng.bit_generator.state = f.rng.bit_generator.state
        log = {"families": []}
        if len(nodes) == 5:
            assert all(t < n * f.steps or not np.isfinite(t) for t in b.cuts)
            log = complete(
                f.config[4], cols, nodes[-1], b.send, b.read, tag == "repeat"
            )
        result = b.metrics()
        live = "".join(
            str(j) for j, t in enumerate(b.cuts) if t >= len(b.commands) * b.steps
        )
        data = {
            "success": result["success"],
            "degrees": result["degrees"],
            "rate": result["rate"],
            "closure": result["closure"],
            "log": log,
            "added": len(b.commands) - n,
            "reads": len(b.readings),
        }
        if tag == "choose" and log["families"]:
            data["covered"] = all(live in family for family in log["families"])
            data["valid_pair"] = "pair" in log and all(
                str(i) in live for i in log["pair"]
            )
        row[tag] = data
        items = {
            "commands": b.commands[n:],
            "states": b.history[1:],
            "hold": b.hold,
            "reads": [x for _, _, x in b.readings],
            "times": [j for _, j, _ in b.readings],
            "kinds": [k for k, _, _ in b.readings],
        }
        for k, v in items.items():
            out[stem + tag + "_" + k] = np.array(v)
    return row


def case(args):
    seed, old, records, out = args
    row = {"seed": seed}
    data = {}
    if old:
        with np.load(records / "trim" / f"{seed}.npz") as z:
            row["irregular"] = trial(seed, "irregular", (old, z), data)
    else:
        for tag in ("irregular", "partial"):
            row[tag] = trial(seed, tag, None, data)
    np.savez_compressed(out / f"{seed}.npz", **data)
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument("records", type=Path)
    p.add_argument("--jobs", type=int, default=1)
    a = p.parse_args()
    out = a.records / "selection"
    out.mkdir(exist_ok=True)
    old = json.loads((HERE / "extra.json").read_text())
    tasks = [(s, None, a.records, out) for s in range(2413000, 2413048)]
    tasks.extend((r["seed"], r, a.records, out) for r in old if "irregular" in r)
    results = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for row in pool.map(case, tasks):
            results.append(row)
            if len(results) % 16 == 0:
                print(len(results), flush=True)
    (HERE / "selection.json").write_text(
        json.dumps(results, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
