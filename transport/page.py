"""Package measured trajectories and the exact-support post-analysis offline."""

import json
from pathlib import Path

import numpy as np

from .report import DATA, MODES


def lines(name):
    return [
        json.loads(line) for line in (DATA / (name + ".jsonl")).read_text().splitlines()
    ]


def build():
    scenes = []
    for r, b in zip(lines("results"), lines("bounds"), strict=True):
        seed = r["seed"]
        with np.load(DATA / "packets" / f"{seed}.npz", allow_pickle=False) as packet:
            goal = packet["destination"]
        modes = []
        for k in MODES:
            m = r[k]
            x = b[k]
            p = np.array([a[1] for a in m["trace"]])
            q = np.array([a[1] for a in m["twin"]["trace"]])
            gap = np.linalg.norm(p - q, axis=1) * 1e3
            modes.append(
                {
                    "allow": m["allow"],
                    "both": m["both"],
                    "radius": x["radius"],
                    "tick": x["tick"],
                    "port": x["port"],
                    "profile": x["profile"],
                    "distance": np.linalg.norm(q - goal, axis=1).round(8).tolist(),
                    "gap": gap.round(7).tolist(),
                    "worst": x["worst"],
                    "width": m["width"],
                    "twin": m["twin"]["hold"] * 1e3,
                    "original": m["hold"] * 1e3,
                }
            )
        scenes.append(
            {
                "seed": seed,
                "arm": r["name"].split("/")[1][:-4],
                "mass": r["mass"],
                "remaining": r["remaining"],
                "delta": r["twin_delta"],
                "acc": r["twin_acc_gap"],
                "modes": modes,
            }
        )
    template = Path(__file__).with_name("viewer.in").read_text()
    (DATA.parents[1] / "results/transport.html").write_text(
        template.replace("@DATA@", json.dumps(scenes, separators=(",", ":")))
    )


if __name__ == "__main__":
    build()
