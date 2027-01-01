"""Post-hoc same-kilogram test with local sensing and replanning on the receiver."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from beam.study import clipped, score
from catfall.motion import HZ
from moor.study import trace, xy
from spindle.policy import Wait

from .plant import Carrier
from .policy import act
from .report import rows


def local(args):
    r, folder = args
    seed, layout = r["seed"], r["layout"]
    src = r["worlds"][r["source"]]
    dst = r["worlds"][1 - r["source"]]
    m = Carrier(seed, dst["kind"], 1, layout)
    heavy, d = m.combined
    heavy.body("load").mass[0] = m.load + src["extra_kg"]
    mj.mj_setConst(heavy, d)
    log = {}
    result = {
        "seed": seed,
        "layout": layout,
        "kg": src["extra_kg"],
        "policy": log,
        "score": {"success": False},
    }
    try:
        act(
            m.n,
            m.goal,
            m.turn,
            lambda u: clipped(m, u),
            m.move,
            m.toggle,
            log,
            adapt=True,
        )
    except Wait as e:
        result["score"]["reason"] = str(e)
    path = trace(m.record)[m.at - 1 :]
    result.update(seconds=m.tick / HZ, events=m.switches)
    if "route" in log:
        result["score"] = score(
            path,
            len(path) - 2900 * log["route"],
            dict(dst, goal=xy(m.goal), turn=m.turn),
            0.001,
        )
    np.savez_compressed(
        folder / f"adapt-{seed}-{layout}.npz",
        path=path.astype("f4"),
        cmd=np.vstack([a[0] for a in m.record]),
        obs=np.vstack([a[1] for a in m.record]).astype("f4"),
        blocks=np.array([len(a[0]) for a in m.record]),
    )
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    data = [(r, args.folder) for r in rows() if r["noise"] == 1]
    with ProcessPoolExecutor(args.jobs) as pool:
        out = list(pool.map(local, data))
    (args.folder / "adapt.json").write_text(
        json.dumps(out, separators=(",", ":"), allow_nan=False) + "\n"
    )
