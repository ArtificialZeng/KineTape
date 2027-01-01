"""Render actual joint anchors for the offline replay, without rerunning trials."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .plant import Machine

HERE = Path(__file__).parent


def scene(row, out):
    n = row["n"]
    seed = row["seed"]
    if "deg" not in row.get("full", {}):
        return [seed, row["group"], row["dead"]]
    machine = Machine(
        seed,
        n,
        row["group"] == "serial" or (row["group"] == "double" and seed % 2 == 0),
        len(row["dead"]),
    )
    d = machine.modes[0][1]
    import mujoco as mj

    mj.mj_forward(machine.modes[0][0], d)
    o = np.array([d.joint(f"p{i}").xanchor.copy() for i in range(n)])
    idx = np.arange(0, 601, 10)
    goal = Rotation.from_rotvec(row["goal"])

    def series(motion):
        R = Rotation.from_rotvec(motion[:, n : n + 3])
        return np.round(np.rad2deg((goal.inv() * R).magnitude())[idx], 5).tolist()

    def pack(data):
        q = data[idx, :n]
        base = data[idx, n + 3 :]
        R = Rotation.from_rotvec(data[idx, n : n + 3]).as_matrix()
        poses = {-1: R}
        x = {-1: base}

        def position(j):
            if j in x:
                return
            i = machine.parent[j]
            position(i)
            x[j] = x[i] + poses[i] @ (o[j] - (o[i] if i != -1 else 0.0))
            poses[j] = (
                poses[i]
                @ Rotation.from_rotvec(q[:, j, None] * machine.axes[j]).as_matrix()
            )

        for j in range(n):
            position(j)
        return (
            np.rint(np.stack([x[j] for j in range(-1, n)], axis=1) * 1000)
            .astype(int)
            .tolist()
        )

    arms = []
    with np.load(out / f"{seed}.npz", allow_pickle=False) as data:
        for name in ("full", "powered", "linear"):
            true = data[name + "_actual"]
            forecast = data[name + "_forecast"]
            arms.append(
                [
                    pack(true),
                    series(true),
                    series(forecast),
                    row[name]["deg"],
                    row[name]["pred_deg"],
                    row[name]["calls"],
                ]
            )
    return [seed, row["group"], row["dead"], row["parent"], arms]


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    args = p.parse_args()
    rows = json.loads((HERE / "scores.json").read_text())
    records = [scene(r, args.out) for r in rows]
    html = (
        (HERE / "template.html")
        .read_text()
        .replace("__DATA__", json.dumps(records, separators=(",", ":")))
    )
    (HERE.parent / "results" / "chord.html").write_text(html)
