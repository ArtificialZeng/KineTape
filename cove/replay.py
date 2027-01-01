"""Replay controller inputs and independently score archived 400 Hz world positions."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from spindle.policy import Wait

from .identify import LIMIT
from .policy import observe_body, perform
from .report import MODES, rows


def distance(path, r):
    a = path[:, 1:] - r["start"]
    g = np.array(r["goal"])
    f = np.clip(a @ g / (g @ g), 0.0, 1.0)
    return np.linalg.norm(a - np.outer(f, g), axis=1).max()


def checkpoint(block, r, expected, yaw):
    errors = np.linalg.norm(block[:, 1:] - r["start"] - r["goal"], axis=1)
    terminal = errors[-100:].max()
    angle = abs(block[-100:, 0] - yaw).max()
    np.testing.assert_allclose(
        [errors.max(), terminal, angle],
        [expected["peak"], expected["error"], expected["yaw"]],
        rtol=0,
        atol=1e-7,
    )
    assert bool(terminal <= 0.001 and angle <= 0.006) == expected["ok"]
    return errors.max()


def continuation(r, state, z, mode):
    log = r[mode]
    commands = []
    headings = [step["to"] for key in ("correct", "route") for step in log.get(key, [])]
    if "arrival" in log:
        headings.insert(0, log["arrival"])
    reads = 0

    def move(u):
        commands.append(u)
        return np.array([log["query"]])

    def ping():
        nonlocal reads
        reads += 1
        assert sum(map(len, commands)) + len(z["early"]) - 1 == log["query_frame"]
        return log["range"]

    def follow(u, feedback=None):
        assert feedback is None
        commands.append(u)
        return headings.pop(0)

    replayed = {}
    try:
        perform(
            state, complex(*r["goal"]), r["turn"], mode, move, ping, follow, replayed
        )
    except Wait as ex:
        assert str(ex) == log["status"] and not log["success"]
    else:
        assert replayed["status"] == log["status"]
        assert len(replayed["route"]) == len(log["route"])
    assert reads == log["queries"] <= 1 and not headings
    if "h" in log:
        np.testing.assert_allclose(log["h"], replayed["h"], atol=2e-6)
    if not commands:
        assert mode not in z and not log["success"]
        return
    if mode == "guided":
        np.testing.assert_allclose(np.vstack(commands)[::20], z["refs"], atol=2e-5)
    assert sum(map(len, commands)) == len(z[mode])
    trajectory = np.vstack([z["early"], z[mode]]).astype(float)
    peak = distance(trajectory, r)
    if "split" not in log:
        np.testing.assert_allclose(peak, log["partial_tube"], atol=1e-7)
        return
    np.testing.assert_allclose(peak, log["tube"], atol=1e-7)
    split = len(trajectory) - 2900 * len(log["route"])
    assert split == log["split"]
    checkpoint(trajectory[:split], r, log["placement"], r["phi"])
    guard = checkpoint(trajectory[split - 100 :], r, log["turn"], r["phi"] + r["turn"])
    motion = bool(log["placement"]["ok"] and log["turn"]["ok"] and guard <= 0.002)
    assert motion == log["motion"]
    assert log["success"] == bool(motion and peak <= 0.020)


def replay(args):
    root, r = args
    with np.load(root / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as z:
        obs, acc = z["obs"], z["acc"]
        assert len(obs) == len(acc) + 2 == r["frames"] + 2
        level = np.maximum(abs(acc.real), abs(acc.imag))
        assert level.max() <= LIMIT and int((level == LIMIT).sum()) == r["clips"]
        commands = []
        t = 0

        def read(u):
            nonlocal t
            commands.append(u)
            start = t
            t += len(u)
            return obs[start:t], acc[max(start - 2, 0) : t - 2]

        log = {"history": []}
        try:
            state = observe_body(r["n"], complex(*r["goal"]), read, log)
        except Wait as ex:
            assert str(ex) == r["decision"]
            state = None
        assert t == len(obs)
        np.testing.assert_allclose(np.vstack(commands)[::20], z["reference"], atol=2e-5)
        for a, b in zip(log["history"], r["history"], strict=True):
            for key in ("state", "event", "seconds"):
                assert a[key] == b[key]
        if "early" in z:
            assert len(z["early"]) == t - r["event"]
            np.testing.assert_allclose(
                distance(z["early"].astype(float), r), r["early"], atol=1e-7
            )
        if state is not None:
            assert r["decision"] == "go"
            assert state.updated.body.site == r["site"]
            np.testing.assert_array_equal(state.updated.body.parent, r["parent"])
            np.testing.assert_allclose(
                state.updated.body.delta, complex(*r["delta"]), atol=1e-7
            )
            modes = MODES if state.updated.body.h is None else ("guided", "frozen")
            for m in modes:
                continuation(r, state, z, m)
    return 1


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("directory", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    cli.add_argument("--scores", type=Path)
    args = cli.parse_args()
    data = rows() if not args.scores else json.loads(args.scores.read_text())
    with ProcessPoolExecutor(args.jobs) as pool:
        print(
            sum(pool.map(replay, [(args.directory, r) for r in data])),
            "records checked",
        )
