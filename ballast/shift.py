"""Post-hoc transfer challenge. Perturb only the silent partner, freeze every command."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from pathlib import Path

import mujoco as mj
import numpy as np

from beam.study import score
from moor.study import trace

from .plant import Carrier
from .report import rows

LEVELS = {
    "minus20": 0.8,
    "minus5": 0.95,
    "plus5": 1.05,
    "plus20": 1.20,
    "same_kg": None,
}


def evaluate(args):
    row, folder = args
    seed, layout = row["seed"], row["layout"]
    with np.load(folder / f"{seed}-{layout}.npz") as z:
        cmd = z["cmd"]
    source = row["worlds"][row["source"]]
    target = row["worlds"][1 - row["source"]]
    changes = [k + 1 for k, _, _ in source["events"]]
    m = Carrier(seed, target["kind"], 1, layout)
    m.move(cmd[: changes[0]])
    report = {}
    paths = {}
    for key, ratio in LEVELS.items():
        mass = source["extra_kg"] if ratio is None else ratio * m.extra
        alt = m.fork()
        alt.record = m.record.copy()
        alt.normal = alt.devices[1]
        alt.switches = []
        heavy = copy(m.combined[0])
        # Additional material is centered, so only the helper's mass changes.
        heavy.body("load").mass[0] = m.load + mass
        d = mj.MjData(heavy)
        mj.mj_setConst(heavy, d)
        alt.combined = heavy, d
        for i, t in enumerate(changes[1:] + [len(cmd)]):
            alt.toggle(i % 2 == 0)
            alt.move(cmd[alt.tick : t])
        p = trace(alt.record)[alt.at - 1 :]
        s = score(
            p,
            len(p) - 2900 * row["policy"]["route"],
            dict(target, goal=row["goal"], turn=row["turn"]),
            0.001,
        )
        k = (m.load + mass) / (m.mass.sum() + m.load + mass) / m.theta
        sensitivity = m.theta if layout == "near" else 1.0
        s.update(
            helper=float(mass),
            ratio=float(k),
            ideal_mm=float(20 * sensitivity * abs(k - m.ratio) / (m.ratio - 1)),
        )
        report[key] = s
        paths[key] = p.astype("f4")
    np.savez_compressed(folder / f"shift-{seed}-{layout}.npz", **paths)
    return {"seed": seed, "layout": layout, "variants": report}


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    data = [(r, args.folder) for r in rows() if r["noise"] == 1]
    with ProcessPoolExecutor(args.jobs) as pool:
        out = list(pool.map(evaluate, data))
    (args.folder / "shift.json").write_text(
        json.dumps(out, separators=(",", ":"), allow_nan=False) + "\n"
    )
