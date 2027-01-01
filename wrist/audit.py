"""High-level replay from measured packets and the stored carrier fit."""

import sys
from pathlib import Path

import numpy as np

from fulcrum.audit import identify, same
from fulcrum.motion import WIDTH

from .bench import command, reachable
from .design import choose, tilt
from .score import load
from .sense import effort, inertia, observe


def replay(d, p, calibration=None):
    if not d["reads"]:
        assert d["failure"]
        return 0, 0
    body, first = identify(d, p) if calibration is None else calibration
    ix, off = d["ports"], d["off"]
    c = inertia(body, p["approach_q"], p["approach_u"], ix, off)
    same(c, d["c"])
    bias = effort(p["empty_u"], off)
    obs = []
    snapshots = []
    for j, record in enumerate(d["reads"]):
        q, u = p[f"q{j}"], p[f"u{j}"]
        if j and "run_q" in p:
            end = j * 1800
            same(q, p["run_q"][end - WIDTH + 1 : end + 1])
            same(u, p["run_u"][end - WIDTH : end])
        h, y = observe(body, bias, ix, off, q, u)
        same(h, record["h"])
        same(y, record["y"])
        obs.append((h, y))
        stage = choose(c, first, d["turn"], obs)
        for field, value in stage.items():
            same(value, record[field])
        snapshots.append(stage)
        if "up" in record:
            assert not stage["enough"]
            up = tilt(c, first, obs, stage)
            goal = np.array(d["goal"])
            goal += (0.30, 0.54)[j] * (d["destination"] - goal)
            same(reachable(body, q[-1, ix], goal, up), record["up"])
    count = 0
    if "run_q" in p:
        assert p["run_q"].shape == (7601, d["n"]) and p["run_u"].shape == (7600, d["n"])
        same(p["run_q"][0], p["q0"][-1])
        assert stage["enough"]
        path = p["run_q"][: 1800 * j + 1, off]
        same(np.max(abs(path - path[0])), d["drift"])
    for mode, b in d["branches"].items():
        source = snapshots[0] if mode == "early" else snapshots[-1]
        if "reuse" in b:
            assert b["reuse"] == "ordered"
            if mode == "early":
                assert len(snapshots) == 1
            if mode == "magnitude":
                ids = source["order"]
                assert np.all(np.diff(np.linalg.norm(c[ids], axis=1)) < 0)
            continue
        try:
            target = command(source, d["turn"], mode)
        except ValueError as exc:
            assert b["failure"] == str(exc)
            continue
        tol = 2.0e-5 if mode == "averaged" else 1.0e-7
        np.testing.assert_allclose(target, b["command"], atol=tol, rtol=1.0e-6)
        count += 1
    return len(obs), count


def audit(root):
    total = decisions = commands = 0
    for d in load():
        with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
            n, k = replay(d, p)
            total += int(n > 0)
            decisions += n
            commands += k
    return total, decisions, commands


if __name__ == "__main__":
    print(audit(Path(sys.argv[1])), "loaded bodies, readings, distinct branch commands")
