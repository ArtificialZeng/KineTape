"""Reconstruct nominal arm markers from the final cohort's planner packets."""

import json
from pathlib import Path

import numpy as np

from .control import Planner
from .report import DATA, read


def record(r):
    with np.load(DATA / f"robust/packets/{r['seed']}.npz", allow_pickle=False) as p:
        pl = Planner(p, robust=True)
        path, _u, d = pl.after_one(p["a1"])
        if r["reads"] == 2:
            pl.second()
            pl.identify(p["a2"])
            path, _u, d = pl.make(r["chosen"] == "lift")
        target = p["destination"].tolist()
        home = p["cloud0"].round(6).tolist()
    note = r[r["chosen"]]
    np.testing.assert_allclose(d["gap"], note["gap"], atol=1e-7)
    b = pl.body
    edge = b.edges[0]
    w, v = edge[4:6]
    a = np.cross(w, v) / (w @ w)
    foot = a + w * ((b.start.p[1] - a) @ w) / (w @ w)
    frames = []
    for j in range(0, len(path[0]), 25):
        pts = b.forward(path[0][j])[0]
        pts[0] = foot
        frames.append(pts)
    return {
        "seed": r["seed"],
        "model": r["model"].split("/")[1].split(".")[0],
        "pos": np.round(frames, 6).tolist(),
        "home": home,
        "target": target,
        "rot": r["rotation"],
        "remaining": r["remaining"],
        "mass": r["mass"],
        "reads": r["reads"],
        "gap1": r["one"]["gap"],
        "gap": note["gap"],
        "changed": r.get("changed", False),
        "ports": b.motors,
        "observed": [a[1:4] for a in note["base"]["trace"]],
        "peak": max(note[z]["point"] for z in ("base", "twin")) * 1000,
        "angle": max(note[z]["angle"] for z in ("base", "twin")),
    }


if __name__ == "__main__":
    rows = [record(r) for r in read(DATA / "robust")]
    t = Path(__file__).with_name("viewer.in").read_text()
    (DATA.parents[1] / "results/lift.html").write_text(
        t.replace("@DATA@", json.dumps(rows, separators=(",", ":")))
    )
