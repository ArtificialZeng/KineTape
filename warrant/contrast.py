"""Can the wider error cap justify the exact same commands on the same data?"""

import json
from pathlib import Path

import numpy as np

from screw.order import family

from .action import LIMIT, cost, retain
from .identify import bound
from .slabs import Unresolved


def test_cap(body, obs, goal, cap):
    m = body.model
    idle = np.setdiff1d(np.arange(len(m.kind)), m.active)
    if np.any(np.asarray(obs["cmd"])[idle] != 0):
        return "support"
    orders = family(m)
    up = np.asarray(obs["up"])
    for step in obs.get("queries", []):
        q, u = np.asarray(step["q"]), np.asarray(step["effort"])
        orders = orders[retain(body, orders, q, u, up, cap)]
        if not len(orders):
            return "inconsistent"
    target = tuple(np.array(x) for x in goal)
    q = np.asarray(obs["desired"])
    if any(np.any(cost(body, p, q, target) > LIMIT) for p in orders):
        return "goal"
    return "covered"


def contrast(args):
    seed, dest = args
    cap = 0.003
    result = {}
    with np.load(dest / f"{seed['seed']}.npz") as f:
        cache = {}
        for key, t in seed["tasks"].items():
            obs = t["final"]
            n = t["stages"][-1]["samples"]
            if not obs["checked"]:
                result[key] = "absent"
                continue
            if n not in cache:
                try:
                    cache[n] = bound(f["X0"], f["y"], f["X"][:n], f["z"][:n], cap)
                except Unresolved as e:
                    cache[n] = str(e)
            item = cache[n]
            result[key] = (
                item if isinstance(item, str) else test_cap(item, obs, t["goal"], cap)
            )
    return result


def compare(dest):
    from concurrent.futures import ProcessPoolExecutor

    rows = json.loads((dest / "calibrated.json").read_text())
    with ProcessPoolExecutor(5) as pool:
        data = list(pool.map(contrast, [(r, dest) for r in rows]))
    for r, v in zip(rows, data, strict=True):
        r["wide"] = v
    (dest / "comparison.json").write_text(
        json.dumps(rows, indent=1, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    import sys

    compare(Path(sys.argv[1]))
