"""Post hoc. Keep all observation windows and stops fixed and vary slide order."""

import argparse
import json
from itertools import permutations
from pathlib import Path
from types import SimpleNamespace as Bag

import numpy as np

from crossdrive.graph import STRIDE, WIDTH, alternative, readout
from keel.fit import Evidence
from odometer.rig import Gear
from plumb.algebra import Frame
from plumb.rig import Machine
from unfold.rig import assess

from .match import pair
from .policy import kinetic
from .report import HERE


def score(row, data):
    r = Machine(row["seed"], row["axes"])
    l = data["law"]
    o = l[0].astype(int)
    g = Gear(o, *l[1:], Gear(o, *data["second"]))

    def endpoint(q):
        return assess(r, data["target"], [g.image(q)])

    note = {"name": row["name"], "issued": endpoint(data["echo_end"]), "orders": []}
    old = np.array(row["echo"]["order"])
    idx = np.flatnonzero(np.linalg.norm(data["W"], axis=1) < 0.2)
    if len(idx) != 3 or not np.all(np.diff(idx) == 1):
        return note
    B = kinetic(pair(data), data["gain"])
    n = len(old)
    for seq in permutations(idx):
        perm = np.arange(n)
        perm[idx] = seq
        path = old[perm]
        f = Frame(
            data["W"][perm],
            data["P"][perm],
            data["up"],
            data["I"],
            float(data["m"]),
            path,
            3,
            3,
            None,
            None,
        )
        case = Bag(o=path, B=B, gain=data["gain"])
        model = Evidence(B, f, Bag(rms=0.0, sol=Bag(x=None, jac=None)))
        keep = np.ones(len(model.obs), bool)
        keep[n * (n - 1) // 2 : n * (n + 1)] = False
        U = np.zeros((len(keep), n, 10))
        U[model.rows, model.labels] = model.base(f)
        A = U.reshape(len(keep), -1)[keep]
        C = np.linalg.solve(
            A.T @ A + np.diag(np.maximum(model.reg, 0.001) ** 2), A.T @ model.obs[keep]
        )
        item = Bag(q=data["echo_plan"], h=Bag(f=f, model=model, C=C))
        ref, obs = data["ref"], data["obs"]
        ticks = np.arange(WIDTH, len(ref) + 1, STRIDE)
        points = [readout(case, obs[j - WIDTH : j], ref[j - WIDTH : j]) for j in ticks]
        x, H = zip(*points, strict=True)
        q = alternative(
            case, item, {"ticks": ticks, "x": x, "H": H}, data["stops"][perm], "finite"
        )
        if np.array_equal(path, old):
            np.testing.assert_allclose(q, data["echo_end"], atol=1e-8)
        note["orders"].append(
            {
                "path": path.tolist(),
                "truth": np.array_equal(path, r.path),
                "kinetic_residual": float(np.linalg.norm(A @ C - model.obs[keep])),
                "endpoint": endpoint(q),
            }
        )
    return note


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    args = ap.parse_args()
    results = []
    for row in json.loads((HERE / "scores.json").read_text()):
        if row["echo"]["status"] == "sent" and not row["echo"]["pass"]:
            with np.load(args.folder / (row["name"] + ".npz"), allow_pickle=False) as z:
                results.append(score(row, z))
    print(json.dumps(results, indent=2, allow_nan=False))
