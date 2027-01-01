"""Build the offline explorer from archived trajectories and scores."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).parent


def read(name):
    return json.loads((HERE / f"{name}.json").read_text())


def pack(wheels):
    data = {}
    cert, stress = read("certificate"), read("stress")
    axis = np.array([1, 2, 3])
    goal = Rotation.from_rotvec(np.deg2rad(37) * axis / np.linalg.norm(axis))
    for key, trial in stress.items():
        with np.load(wheels / f"robust{key}.npz") as z:
            states = z["states"][:, 1, :, :4]
        items = []
        for a, b, q in zip(cert[key]["cases"], trial["rows"], states, strict=True):
            assert a["live"] == b["live"]
            err = np.rad2deg(
                (goal.inv() * Rotation.from_quat(q, scalar_first=True)).magnitude()
            )
            assert abs(err[-1] - b["corner"]["degrees"]) < 1.0e-9
            items.append(
                {
                    "live": a["live"],
                    "bound": a["nanodegrees"] / 1.0e9,
                    "corner": b["corner"]["degrees"],
                    "trace": [3700, *np.rint(100 * err).astype(int).tolist()],
                }
            )
        data[key] = items
    for key in ("fresh", "matched"):
        data[key] = [
            {
                "seed": r["seed"],
                "tree": r["group"] == "tree",
                "survey": max(r["survey"]),
                "ok": r["blind"]["success"] and max(r["survey"]) <= 2,
                "scores": {
                    k: r[k]["deg"] for k in ("blind", "nominal", "reverse") if k in r
                },
            }
            for r in read(key)
        ]
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("wheels", type=Path)
    data = pack(p.parse_args().wheels)
    template = (HERE / "template.html").read_text()
    (HERE.parent / "results/chorus.html").write_text(
        template.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    )
