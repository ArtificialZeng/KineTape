"""Offline policy and independent score replay. No physics engine or ground truth in planning."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from cove.identify import LIMIT
from cove.replay import distance
from spindle.policy import Wait

from .gate import EPS
from .learn import discover
from .policy import act
from .report import MODES, rows


def check(log, full, r, prefix):
    goal = np.array(r["goal"]) + r["start"]
    errors = np.linalg.norm(full[:, 1:] - goal, axis=1)
    if log["reads"]:
        miss = errors[prefix - 1 + log["scan_ticks"]]
        np.testing.assert_allclose(miss, log["at_stop"], rtol=0, atol=1e-7)
    corridor = distance(full, r)
    np.testing.assert_allclose(corridor, log["tube"], rtol=0, atol=1e-7)
    if "split" not in log:
        assert not log["success"]
        return
    split = len(full) - 2900 * len(log["route"])
    assert log["split"] == split
    p = errors[split - 100 : split].max()
    y = abs(full[split - 100 : split, 0] - r["phi"]).max()
    q = errors[-100:].max()
    z = abs(full[-100:, 0] - r["phi"] - r["turn"]).max()
    peak = errors[split - 100 :].max()
    np.testing.assert_allclose(
        [p, y, q, z, peak],
        [log[k] for k in ("placement", "heading", "final", "turn", "peak_drift")],
        rtol=0,
        atol=1e-7,
    )
    assert log["success"] == bool(
        max(p, q) <= log["tol"]
        and max(y, z) <= 0.006
        and peak <= 0.002
        and corridor <= 0.020
    )


def branch(r, z, f, mode):
    log = r[mode]
    commands = []
    headings = [step["to"] for key in ("correct", "route") for step in log.get(key, [])]
    if "arrival" in log:
        headings.insert(0, log["arrival"])
    t = reads = ranges = 0
    if log["reads"]:
        obs, acc = z[mode + "_x"], z[mode + "_a"]
        levels = z[mode + "_switch"]
        assert len(levels) == log["reads"]
        assert max(abs(levels[:, 1])) <= EPS
        assert not np.any(levels[:-1].sum(1) >= 0)
        assert len(obs) == len(acc) == log["scan_ticks"]
        assert np.maximum(abs(acc.real), abs(acc.imag)).max() <= LIMIT

    def advance(u):
        nonlocal t
        commands.append(u)
        start = t
        t += len(u)
        return obs[start:t], acc[start:t]

    def detect(axis):
        nonlocal reads
        np.testing.assert_allclose(axis, complex(*log["axis"]), atol=1e-9)
        assert t == log["pulses"][reads]
        bit = bool(sum(levels[reads]) >= 0)
        reads += 1
        return bit

    def move(u):
        commands.append(u)
        return np.array([log["query"]])

    def ping():
        nonlocal ranges
        ranges += 1
        return log["range"]

    def follow(u, feedback=None):
        assert feedback is None
        commands.append(u)
        return headings.pop(0)

    output = {}
    try:
        act(
            f,
            complex(*r["goal"]),
            r["turn"],
            log["tol"],
            mode,
            advance,
            detect,
            move,
            ping,
            follow,
            output,
        )
    except Wait as ex:
        assert str(ex) == log["reason"] and not log["success"]
    else:
        assert output["status"] == log["status"]
    assert reads == log["reads"] and ranges == log["queries"] and not headings
    for k in ("planned", "feasible", "pulses", "stop"):
        assert output.get(k) == log.get(k)
    for k in ("lo", "hi", "h", "risk"):
        if k in log:
            np.testing.assert_allclose(output[k], log[k], atol=2e-6)
    if not commands:
        assert not log["success"] and mode not in z
        return
    if mode == "task":
        np.testing.assert_allclose(np.vstack(commands)[::20], z["refs"], atol=2e-5)
    tail = z[mode]
    assert sum(map(len, commands)) == len(tail)
    head = z["early"][: len(f.obs) - r["event_ref"]]
    full = np.vstack([head, tail]).astype(float)
    check(log, full, r, len(head))


def replay(args):
    root, r = args
    with np.load(root / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as z:
        obs, acc = z["obs"], z["acc"]
        assert len(obs) == len(acc) + 2 == r["prefix"] * 400
        assert np.maximum(abs(acc.real), abs(acc.imag)).max() <= LIMIT
        t = 0
        earlier = []

        def read(u):
            nonlocal t
            start = t
            t += len(u)
            return obs[start:t], acc[max(0, start - 2) : t - 2]

        checklog = {}
        try:
            f = discover(
                r["n"], complex(*r["goal"]), r["turn"], read, checklog, earlier.append
            )
        except Wait as exc:
            assert str(exc) == r["decision"]
            f = None
        assert t == len(obs)
        for a, b in zip(checklog.get("history", []), r.get("history", []), strict=True):
            assert (a["sec"], a["state"]) == (b["sec"], b["state"])
        if "early" in r:
            np.testing.assert_allclose(
                distance(z["early"].astype(float), r), r["early"], atol=1e-7
            )
        if f is not None:
            assert (f.model.body.h is None) == (r["decision"] == "scan")
            for k in ("parent", "site", "event"):
                assert checklog[k] == r[k]
        for m in MODES:
            if m in r:
                branch(r, z, earlier[0] if m == "force9" else f, m)
        return sum(m in r for m in MODES)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("directory", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(replay, [(args.directory, r) for r in rows()]))
    print(len(results), "bodies,", sum(results), "continuations checked")
