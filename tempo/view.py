"""Embed actual stroke endpoints, analytic lower bounds and the two-rotor contrast."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .report import HERE, read


def case(row, folder):
    seed = row["seed"]
    with np.load(folder / f"{seed}.npz") as z:
        v = z["A"][:, row["live"]]
        v = v / np.linalg.norm(v)
        trail = z["trail"]
        R = Rotation.from_quat(trail[:, 4:8], scalar_first=True)
        goal = Rotation.from_matrix(z["goal"])
        points = R.apply(v)
        err = np.rad2deg((goal.inv() * R).magnitude())
        events = [[0, *v, row["goal_degrees"], "start", 0]]
        pos = 0
        for j, k, xs, tag, begin, end, n in row["moves"]:
            for i in range(pos + (2 if k and xs else 1) - 1, n, 2 if k and xs else 1):
                events.append([trail[i, 0], *points[i], err[i], tag, j + 1])
            pos = n
        return {
            "seed": seed,
            "events": events,
            "target": goal.apply(v).tolist(),
            "cycles": row["cycles"],
            "live": row["live"] + 1,
            "reads": row["reads"],
            "locked": np.rad2deg(row["required_tilt"]),
            "peak": row["passive_speed"],
            "seconds": row["seconds"],
            "final": row["degrees"],
            "ok": row["pass"],
            "angle": row.get("axis_degrees"),
            "home": row["closure"],
        }


def build(folder):
    cases = [case(r, folder) for k in ("single", "twin") for r in read(k)]
    s = (HERE / "template.html").read_text()
    data = json.dumps(cases, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    (HERE.parent / "results" / "tempo.html").write_text(s.replace("@DATA@", data))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    build(p.parse_args().folder)
