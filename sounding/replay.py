"""Replay the policy without simulator access and check all archived world traces."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from moor.policy import pivot
from spindle.policy import Wait

from .policy import deliver, discover, measure, target
from .report import MODES, rows


def check_score(block, expected, r, angle):
    xyz = block.astype(float)
    goal = complex(*r["start"]) + complex(*r["goal"])
    error = abs(xyz[:, 1] + 1j * xyz[:, 2] - goal)
    terminal = error[-100:].max()
    heading = abs(xyz[-100:, 0] - angle).max()
    np.testing.assert_allclose(
        [terminal, heading], [expected["error"], expected["yaw"]], rtol=0, atol=1.0e-7
    )
    assert expected["ok"] == bool(terminal <= 0.001 and heading <= 0.006)
    return max(error)


def verify(r, z, k, mode):
    log = r[mode]
    commands = []
    reads = 0

    def move(u):
        commands.append(u)
        return z[mode + "_sample"][None, :]

    def ping():
        nonlocal reads
        reads += 1
        return log["distance"]

    def follow(u, feedback=None):
        assert feedback is None
        commands.append(u)
        return next(headings)

    pose = (
        np.random.default_rng(r["seed"] + 813114).choice([-0.38, 0.38], size=r["n"])
        if mode == "random"
        else None
    )
    report = {}
    try:
        h, x = measure(k, move, ping, mode, report, pose)
        np.testing.assert_allclose(h, log["h"], atol=2.0e-6)
        plan = target(k, complex(*r["goal"]), r["turn"], h)
    except Wait as exc:
        assert str(exc) == log["status"] and not log["success"]
    else:
        headings = iter(log["place"])
        path = deliver(plan, x, follow)
        assert len(path) == len(log["place"])
        headings = iter([p["to"] for p in log["route"]])
        turns, status = pivot(plan, r["turn"], path[-1], follow)
        assert len(turns) == len(log["route"]) and status == log["status"]
        start = z[mode + "_place"]
        tail = z[mode + "_turn"]
        assert len(start) == 100 and len(tail) == 100 + 2900 * len(turns)
        np.testing.assert_array_equal(start, tail[:100])
        check_score(start, log["placement"], r, r["phi"])
        peak = check_score(tail, log["turn"], r, r["phi"] + r["turn"])
        np.testing.assert_allclose(peak, log["turn"]["peak"], atol=1.0e-7)
        assert log["success"] == bool(
            log["placement"]["ok"] and log["turn"]["ok"] and peak <= 0.002
        )
    assert log["queries"] == reads <= 1
    if "gain" in log:
        np.testing.assert_allclose(report["gain"], log["gain"], atol=1.0e-7)
    if mode == "active" and commands:
        np.testing.assert_allclose(np.vstack(commands)[::20], z["command"], atol=2.0e-5)


def replay(arg):
    root, r = arg
    file = root / f"{r['seed']}-{r['kind']}-{r['layout']}.npz"
    with np.load(file, allow_pickle=False) as z:
        obs, acc = z["obs"], z["acc"]
        assert len(obs) == len(acc) + 2
        end = 0

        def read(u):
            nonlocal end
            prev = end
            end += len(u)
            return obs[prev:end], acc[max(0, prev - 2) : end - 2]

        history, k = discover(r["n"], complex(*r["goal"]), read)
        assert end == len(obs)
        for a, b in zip(history, r["history"], strict=True):
            assert (a["state"], a["event"], a["seconds"]) == (
                b["state"],
                b["event"],
                b["seconds"],
            )
        assert ("active" in r) == (k is not None)
        if k is not None:
            assert r["fit_site"] == k.body.site
            np.testing.assert_array_equal(k.body.parent, r["fit_parent"])
            np.testing.assert_allclose(
                k.body.delta, complex(*r["fit_delta"]), atol=1.0e-7
            )
            for mode in MODES if k.body.h is None else ("active",):
                verify(r, z, k, mode)
    return 1


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("directory", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    cli.add_argument("--scores", type=Path)
    args = cli.parse_args()
    cohort = rows() if args.scores is None else json.loads(args.scores.read_text())
    with ProcessPoolExecutor(args.jobs) as pool:
        print(
            sum(pool.map(replay, [(args.directory, r) for r in cohort])), "runs checked"
        )
