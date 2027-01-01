"""Reproduce the adaptive flight from sensor logs without importing MuJoCo."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from weave.policy import join

from .control import diagnose, finish, probe, reach
from .identify import fit
from .report import ALL, SEVEN
from .survey import survey, turns


def replay(sites, goal, initial, slew, query):
    n = (initial.shape[1] - 7) // 2
    index = 0

    def read(arr, u):
        np.testing.assert_allclose(arr[:, :n], u, rtol=1.0e-5, atol=1.0e-6)
        return arr[:, n : 2 * n], arr[:, 2 * n : 2 * n + 4], arr[:, 2 * n + 4 :]

    def play(u):
        nonlocal index
        index += len(u)
        return read(initial[index - len(u) : index], u)

    raw, u = survey(n, sites, play)
    body = fit(raw, u)
    v = reach(body, u[-1], turns(raw[1][-1]), goal)
    x = read(slew, v)
    h = diagnose(body, u[-1], v, x)
    a, enabled = probe(body, v[-1], h, "ask", turns(x[1][-1]), goal)
    y = read(query, a)
    t = np.vstack((v, a))
    o = join([x, y])
    p = diagnose(body, u[-1], t, o)
    tape, _, calls = finish(body, u[-1], t, o, p, goal)
    return enabled, p, tape, calls


def main():
    p = argparse.ArgumentParser()
    p.add_argument("file", type=Path)
    p.add_argument("--branch", choices=ALL, default="hold0")
    p.add_argument("--save", type=Path)
    a = p.parse_args()
    records = json.loads(Path(__file__).with_name("scores.json").read_text())
    r = next(row for row in records if row["seed"] == int(a.file.stem))
    if "invalid" in r:
        print("Unavailable model:", r["invalid"])
        return
    b = a.branch
    e = r["events"][b]
    use = e["use"]
    with np.load(a.file, allow_pickle=False) as data:
        paths = (
            ("common" if b in SEVEN else b) + "_slew",
            ("healthy" if use == "wait" and b in SEVEN else b) + "_" + use + "_read",
        )
        active, verdict, tape, calls = replay(
            Rotation.from_rotvec(r["sites"]).as_matrix(),
            Rotation.from_rotvec(r["goal"]).as_matrix(),
            data["survey"],
            data[paths[0]],
            data[paths[1]],
        )
        assert active == e["ask"]
        for k in ("mode", "port"):
            assert verdict[k] == e[use]["verdict"][k]
        np.testing.assert_allclose(
            tape, data[b + "_" + use + "_tape"], rtol=1.0e-4, atol=2.0e-5
        )
        if a.save:
            np.save(a.save, tape)
        print(use, verdict["mode"], verdict["port"], calls, "virtual trials")


if __name__ == "__main__":
    main()
