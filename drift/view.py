"""Make a standalone figure from all logged terminal rotations. No physics simulation."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .report import SEVEN


def frame(r, root):
    gi = Rotation.from_rotvec(r["goal"]).inv()
    with np.load(root / f"{r['seed']}.npz") as data:
        w = []
        for k in SEVEN:
            arms = []
            for mode in ("move", "wait"):
                # Samples every 20 ms beginning 120 ms before the decision step.
                prev = data["common_slew"][-60::10, 12:16]
                key = ("healthy_wait" if mode == "wait" else k + "_move") + "_read"
                q = data[key][::10, 12:16]
                raw = Rotation.from_quat(np.vstack([prev, q]), scalar_first=True)
                rest = Rotation.from_rotvec(data[k + "_" + mode + "_actual"][::10])
                a = Rotation.concatenate([raw, rest])
                arms.append(np.rad2deg((gi * a).as_rotvec()))
            w.append(arms)
    W = np.array(w)
    first = W[0, 0, 0]
    y = first / np.linalg.norm(first)
    xy = W.reshape(-1, 3)
    x = np.linalg.svd(xy - np.outer(xy @ y, y), full_matrices=False)[2][0]
    x = x * np.sign(x[np.argmax(abs(x))])
    lines = W @ np.stack((x, -y), axis=1)
    scores = [[r["events"][k][a]["deg"] for a in ("move", "wait")] for k in SEVEN]
    return [
        r["seed"],
        r["group"],
        r["survey"],
        scores,
        np.rint(lines * 10000).astype(int).tolist(),
    ]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    root = p.parse_args().root
    home = Path(__file__).parent
    data = [frame(r, root) for r in json.loads((home / "scores.json").read_text())]
    html = (
        (home / "template.html")
        .read_text()
        .replace("__DATA__", json.dumps(data, separators=(",", ":")))
    )
    (home.parent / "results" / "drift.html").write_text(html)


if __name__ == "__main__":
    main()
