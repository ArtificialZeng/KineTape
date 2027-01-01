"""Use only archived sensor inputs in the policy. Audit physical scores separately."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.gate import EPS
from cove.identify import LIMIT
from cove.replay import distance
from keystone.chord import REST
from spindle.policy import Wait

from .policy import act
from .report import MODES, rows


def close(x, y):
    np.testing.assert_allclose(x, y, rtol=0, atol=1.0e-7)


def reproduce(r, z):
    obs, acc, calls = z["obs"], z["acc"], z["wake_switch"]
    a = r["wake"]
    assert len(acc) == a["acc"] and len(calls) == a["reads"]
    assert np.maximum(abs(acc.real), abs(acc.imag)).max() <= LIMIT
    commands = []
    log = {}
    i = j = t = 0

    def move(u):
        nonlocal t
        start = t
        t += len(u)
        commands.append(u)
        return obs[start:t]

    def read(u):
        nonlocal i
        n = len(u) - (2 if not i else 0)
        if i:
            assert i == 1598 and log["choice"] == "burst" and not j
        i += n
        return move(u), acc[i - n : i]

    def detect(axis):
        nonlocal j
        assert log["choice"] == "switch" and i == 1598
        tick, level, err = calls[j]
        assert tick == t - log["decision"] and abs(err) <= EPS
        close(axis, complex(*a["axis"]))
        j += 1
        assert j == len(calls) or level + err < 0
        return bool(level + err >= 0)

    try:
        act(r["n"], complex(*r["goal"]), r["turn"], read, move, detect, log)
    except Wait as ex:
        assert str(ex) == a["reason"] and not a["success"]
    else:
        assert "final" in a
        for x, y in zip(log["shots"], a["shots"], strict=True):
            for name in ("estimate", "consensus", "tick", "gap"):
                close(x[name], y[name])
    for key in (
        "attempts",
        "decision",
        "event",
        "choice",
        "delay",
        "site",
        "parent",
        "pulses",
        "commit",
        "route",
        "correct",
    ):
        assert log.get(key) == a.get(key)
    assert i == len(acc) and j == len(calls) and t == len(obs)
    np.testing.assert_allclose(np.vstack(commands)[::20], z["refs"], atol=2e-5)


def audit(z, r):
    count = 0
    for m in MODES:
        a = r[m]
        if "split" not in a:
            assert not a["success"]
            continue
        x = z[m].astype(float)
        error = x[:, 1:] - r["start"] - np.array(r["goal"])
        dist = np.linalg.norm(error, axis=1)
        yaw = x[:, 0] - r["phi"]
        t = len(x) - 2900 * a["route"]
        assert t == a["split"] and len(x) == a["commit"] - r[
            "event_ref"
        ] + 1400 + 2900 * (a["route"] + a["correct"])
        s = slice(t - 100, t)
        p = dist[s].max()
        y = abs(yaw[s]).max()
        q = dist[-100:].max()
        w = abs(yaw[-100:] - r["turn"]).max()
        peak = dist[t - 100 :].max()
        tube = distance(x, r)
        close(
            [p, y, q, w, peak, tube],
            [
                a[k]
                for k in ("placement", "heading", "final", "turn", "peak_drift", "tube")
            ],
        )
        assert a["success"] == bool(
            max(p, q) <= 0.001
            and max(y, w) <= 0.006
            and peak <= 0.002
            and tube <= 0.020
        )
        if m == "wake":
            for shot, b in zip(a["shots"], z["alternatives"], strict=True):
                j = a["commit"] + shot["tick"] - r["event_ref"] - 1
                close(shot["before"], error[j])
                close(shot["after"], error[j + REST])
                for key, v in zip(("held", "projected"), b, strict=True):
                    close(shot[key], v[-1, 1:] - np.array(r["start"]) - r["goal"])
        count += 1
    return count


def replay(args):
    root, r, only = args
    name = f"{r['seed']}-{r['layout']}-{r['kind']}"
    with np.load(root / f"{name}.npz", allow_pickle=False) as z:
        if not only:
            reproduce(r, z)
        return audit(z, r)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("directory", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    cli.add_argument("--scores-only", action="store_true")
    args = cli.parse_args()
    with ProcessPoolExecutor(args.jobs) as pool:
        results = list(
            pool.map(replay, [(args.directory, r, args.scores_only) for r in rows()])
        )
    print(len(results), "bodies,", sum(results), "completed paths checked")
