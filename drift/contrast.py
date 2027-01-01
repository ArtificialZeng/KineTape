"""Measure the post-hoc kinematic baseline once, from the same prefix."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .local import missing, steer
from .plant import Flight
from .study import OTHER, SEVEN, degrees, turns


def case(args):
    row, root, save = args
    r = Flight(row["seed"], row["group"] == "serial", "normal")
    rec = {"seed": r.seed, "events": {}}
    random_port = r.j
    traces = {}
    with np.load(root / f"{r.seed}.npz") as data:
        s = data["survey"]
        # Reconstruct the physical state from recorded commands. No repeated identification.
        r.play(s[:, :6])
        before = r.save()
        v = data["common_slew"]
        for k in SEVEN + OTHER:
            e = row["events"][k]
            a = data[k + "_move_read"]
            rate = v if k in SEVEN else data[k + "_slew"]
            j = missing(rate, a)
            item = {"port": j, "port_ok": j == e["port"]}
            rec["events"][k] = item
            if k not in SEVEN:
                continue
            u = steer(s, v, a, r.goal)
            r.set_event(
                e["event"], e["port"] if k != "healthy" else random_port, r.late
            )
            r.restore(before)
            r.step(v[:, :6])
            r.step(a[:, :6])
            begin = turns(r.state[4:8])
            actual = turns(np.vstack((r.step(u)[1], r.state[4:8])))
            ref = Rotation.from_rotvec(data[k + "_move_actual"][0]).as_matrix()
            np.testing.assert_allclose(begin, ref, rtol=0.0, atol=1.0e-11)
            err = float(degrees(r.goal.T @ actual[500:]).max())
            item.update(deg=err, success=err <= 0.25)
            traces[k + "_command"] = u
            traces[k + "_actual"] = Rotation.from_matrix(actual).as_rotvec()
    np.savez_compressed(save / f"{r.seed}.npz", **traces)
    return rec


def main():
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    path = Path(__file__).parent
    rows = json.loads((path / "scores.json").read_text())
    with ProcessPoolExecutor(5) as pool:
        records = list(pool.map(case, [(row, a.root, a.out) for row in rows]))
    (path / "local.json").write_text(json.dumps(records, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    main()
