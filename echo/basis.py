"""Post hoc. Give the passive nuisance fit the hidden mixing basis, or learn cubic interactions."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations_with_replacement
from pathlib import Path

import numpy as np

from plumb.rig import Machine
from tare.encoder import inputs
from unfold.agent import ERRORS
from unfold.rig import assess

from .match import pair
from .policy import solve
from .report import HERE


def remove(raw, basis):
    p = pair(raw)
    n = p.a.shape[-1]

    def augment(a):
        x = a[:, 0] / 0.02
        if basis is not None:
            return np.column_stack([(x @ basis.T) ** j for j in range(2, 9)])
        parts = []
        for j in [2, 3]:
            ids = np.array(list(combinations_with_replacement(range(n), j)))
            parts.append(np.prod(x[:, ids], axis=2))
        return np.column_stack(parts)

    X, y = inputs(p.a, p.u)
    U, V = augment(p.a), augment(p.b)
    Z = np.column_stack((X, U[:-1]))
    scale = np.linalg.norm(Z, axis=0)
    C = (np.linalg.lstsq(Z / scale, y, rcond=1.0e-9)[0] / scale[:, None])[X.shape[1] :]
    return dict(raw, u=p.u - U @ C, v=p.v - V @ C)


def test_row(job):
    folder, r = job
    plant = Machine(r["seed"], r["axes"])
    row = {"name": r["name"]}
    with np.load(folder / (r["name"] + ".npz"), allow_pickle=False) as z:
        raw = {"a": z["a"], "u": z["u"], "b": z["passive_b"], "v": z["passive_v"]}
        for name, basis in (("given", z["mixing"]), ("cubic", None)):
            try:
                revised = remove(raw, basis)
                _, item = solve(revised, r["estimated"], z["delta"], z["turn"])
                row[name] = assess(plant, z["target"], [item.q])
            except ERRORS as exc:
                row[name] = {"ok": False, "error": str(exc)}
    return row


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    data = json.loads((HERE / "scores.json").read_text())
    with ProcessPoolExecutor(args.jobs) as pool:
        out = list(
            pool.map(
                test_row, [(args.folder, r) for r in data if r["family"] == "coupled"]
            )
        )
    print(json.dumps(out, indent=2, allow_nan=False))
