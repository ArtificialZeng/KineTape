"""Build an offline viewer from archived observations, without advancing physics."""

import json
from pathlib import Path

import numpy as np

from .adaptive import decide, infer
from .identify import discover
from .paired import select
from .report import DATA, read


def rounded(p):
    return np.round(p, 7).tolist()


def display(kind, r):
    with np.load(DATA / kind / f"{r['seed']}.npz", allow_pickle=False) as p:
        x = p["measurements"]
        clouds = [p[f"cloud{i}"] for i in range(3)]
        if kind == "paired":
            b, ids, *_ = discover(
                clouds,
                np.stack([np.zeros(x.shape[2]), x[1, 0], x[3, 0]]),
                int(p["targets"][0]),
                0.0,
            )
            goals = r["goals"]
        else:
            b, ids, tip, end = infer(p)
            goals = [
                {
                    **r,
                    "target": int(p["target"]),
                    "goal": p["goal"].tolist(),
                    "ports": list(range(b.n)),
                }
            ]
        np.testing.assert_array_equal(ids, r["ids"])
        group = []
        for g in goals:
            goal = np.asarray(g["goal"])
            measurements = x[: g["samples"]]
            if kind == "paired":
                local, tip, ports, end = select(
                    b,
                    ids,
                    {"measurements": measurements, "target": g["target"], "goal": goal},
                )
            else:
                local, ports = b, np.arange(b.n)
            prog, diag = decide(local, tip, goal, end, measurements[:, :, ports])
            assert (
                diag["why"] == "commit" and diag["order"] == g["decisions"][-1]["order"]
            )
            path, forces = prog
            track = np.array([local.forward(q)[0][tip] for q in path[0][::20]])
            assert np.linalg.norm(track[-1] - goal) < 0.0003
            keep = {
                k: g[k]
                for k in [
                    "decisions",
                    "ports",
                    "target",
                    "samples",
                    "remaining",
                    "commit",
                    "hold",
                    "passed",
                    "goal",
                ]
            }
            group.append(
                {**keep, "track": rounded(track), "effort": rounded(forces[::20])}
            )
        return {
            "seed": r["seed"],
            "name": r.get("name", "mixed"),
            "labels": r["labels"],
            "ids": r["ids"],
            "clouds": [rounded(c) for c in clouds],
            "tasks": group,
        }


if __name__ == "__main__":
    out = [display(k, r) for k in ["paired", "adaptive"] for r in read(k)]
    folder = Path(__file__).parent
    html = (
        (folder / "viewer.in")
        .read_text()
        .replace("@DATA@", json.dumps(out, separators=(",", ":")))
    )
    (folder.parent / "results/orbit.html").write_text(html)
