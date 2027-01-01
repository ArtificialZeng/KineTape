"""Reconstruct the primary policy from sensors. Separately audit all world traces."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from beam.gate import EPS
from beam.learn import discover
from cove.identify import LIMIT
from cove.replay import distance
from spindle.policy import Wait

from .chord import REST
from .policy import commit, run
from .report import MODES, rows


def close(x, y):
    np.testing.assert_allclose(x, y, rtol=0, atol=1e-7)


def audit(z, r):
    count = 0
    for m in MODES:
        a = r.get(m, {})
        if "split" not in a:
            assert not a.get("success")
            continue
        x = np.vstack((z["early"], z[m])).astype(float)
        d = np.linalg.norm(x[:, 1:] - r["start"] - np.array(r["goal"]), axis=1)
        yaw = x[:, 0] - r["phi"]
        t = len(x) - 2900 * a["route"]
        assert t == a["split"]
        s = slice(t - 100, t)
        p = d[s].max()
        y = abs(yaw[s]).max()
        q = d[-100:].max()
        w = abs(yaw[-100:] - r["turn"]).max()
        peak = d[t - 100 :].max()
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
        if m == "chord":
            for shot, b in zip(a["shots"], z["passive"], strict=True):
                j = len(z["early"]) + shot["tick"] - 1
                for key, v in (
                    ("actual", x[j]),
                    ("after", x[j + REST]),
                    ("held", b[-1]),
                ):
                    close(shot[key], v[1:] - np.array(r["start"]) - r["goal"])
                close(b[-1, 0], shot["held_yaw"])
        count += 1
    return count


def reproduce(z, r):
    obs, acc = z["obs"], z["acc"]
    assert len(obs) == len(acc) + 2 == r["commit"]
    assert np.maximum(abs(acc.real), abs(acc.imag)).max() <= LIMIT
    levels = z["switch"]
    assert len(levels) == r["reads"]
    t = j = i = 0
    commands = []
    output = {}
    goal = complex(*r["goal"])

    def read(u):
        nonlocal t
        start = t
        t += len(u)
        return obs[start:t], acc[max(0, start - 2) : t - 2]

    def detect(axis):
        nonlocal i
        tick, level, err = levels[i]
        assert tick == t - len(f.obs) and abs(err) <= EPS
        close(axis, complex(*r["axis"]))
        i += 1
        assert i == len(levels) or level + err < 0
        return bool(level + err >= 0)

    def move(u):
        nonlocal j
        commands.append(u)
        j += len(u)
        return post[j - len(u) : j]

    try:
        f = discover(r["n"], goal, r["turn"], read, output)
        h = commit(f, goal, read, detect, output)
        post = z.get("post", [])
        run(h, goal, r["turn"], move, "chord", output)
    except Wait as ex:
        assert str(ex) == r.get("refusal", r.get("chord", {}).get("reason"))
    else:
        assert j == len(post)
        np.testing.assert_allclose(np.vstack(commands)[::20], z["refs"], atol=2e-5)
        for a, b in zip(output["shots"], r["chord"]["shots"], strict=True):
            for k in ("kind", "stage", "tick"):
                assert a[k] == b[k]
            close(a["estimate"], b["estimate"])
    assert t == len(obs) and i == len(levels)
    for key in ("event", "site", "parent", "stop", "pulses"):
        assert output.get(key) == r.get(key)


def replay(args):
    root, r, only = args
    with np.load(root / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as z:
        if not only:
            reproduce(z, r)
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
