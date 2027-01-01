"""Intervene on the grip of the same serial chain before pickup."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

from .choose import choose
from .plant import Stream
from .policy import body, deliver, install
from .study import plain, tracefile


def trial(args):
    seed, out = args
    rng = np.random.default_rng(seed + 173897)
    at = int(rng.integers(70, 196))
    shift = rng.uniform(0.006, 0.012)
    params = {"serial": True, "slide": True, "encoder_sd": 1.0e-6}
    root = Stream(seed, **params)
    row = {
        "seed": seed,
        "goal": root.goal,
        "theta": root.theta,
        "parent": root.parent,
        "onset": at,
        "step": shift,
    }
    arrays = {}
    emp = body(6, root.play)
    tracefile(arrays, "empty_", root, 0)
    cache = {}
    if emp is not None:
        model, bias, err = emp
        proposal, values = choose(root.log[0][2:], model)
        row.update(scores=values, predicted=model[0], quality=err)
        for arm, index in [
            ("tip", root.holder),
            ("one", int(root.parent[root.holder])),
            ("base", int(np.flatnonzero(root.parent == -1)[0])),
            ("chosen", proposal),
        ]:
            if index in cache:
                row[arm] = cache[index]
                continue
            r = Stream(seed, mount=index, **params)
            assert (
                np.array_equal(r.axes, root.axes)
                and np.array_equal(r.p, root.p)
                and r.theta == root.theta
            )
            r.sensor.bit_generator.state = root.sensor.bit_generator.state
            r.state = root.state.copy()
            r.clock = root.clock
            r.pickup(at, shift)
            path = []
            j = index
            while j != -1:
                path.insert(0, j)
                j = r.parent[j]
            setup, history = install(model, bias, r.play)
            entry = {
                "mount": index,
                "history": history,
                "path": path,
                "status": "load",
                "record": arm,
            }
            if setup is not None:
                load = setup[0]
                status, trace = deliver(model, setup, r.goal, r.play, bias)
                entry.update(
                    theta=load[1], inferred=load[2], trace=trace, status=status
                )
            pos = np.vstack([s[1].T[1:] for s in r.trip]) - r.initial
            entry.update(
                error=np.linalg.norm(pos[-1] - r.goal),
                position=pos[-1],
                trail=pos[4::5],
                time=len(pos) * 0.01,
            )
            arrays[arm + "_truth"] = pos
            tracefile(arrays, arm + "_", r, 0)
            cache[index] = row[arm] = entry
        for other in ("one", "base", "chosen"):
            assert np.array_equal(
                arrays["tip_u"][:455], arrays[row[other]["record"] + "_u"][:455]
            )
    if out:
        np.savez(out / f"grip-{seed}.npz", **arrays)
    return row


def prefix(d):
    e = d["history"][1]
    return e[2] == d["path"] and e[4] > 1.0e-5 and e[3] < 8.0e-6


def hit(r, arm):
    return (
        arm in r
        and prefix(r[arm])
        and abs(r[arm]["history"][1][1] - r["theta"]) <= 0.01
    )


def summary(rows):
    B = [r for r in rows if "chosen" in r]

    def count(f):
        return sum(int(f(r)) for r in B)

    def arm(name):
        def committed(r):
            return "theta" in r[name]

        return {
            "prefix": count(lambda r: hit(r, name)),
            "strength": float(np.median([r[name]["history"][1][4] for r in B])),
            "accepted": count(committed),
            "identified": count(
                lambda r: (
                    committed(r)
                    and abs(r[name]["theta"] - r["theta"]) <= 0.01
                    and r[name]["path"] == r[name]["inferred"]
                )
            ),
            "success": count(
                lambda r: r[name]["status"] == "stop" and r[name]["error"] <= 0.001
            ),
            "false": count(
                lambda r: r[name]["status"] == "stop" and r[name]["error"] > 0.001
            ),
        }

    def pair(a, b):
        x = count(lambda r: hit(r, a) and not hit(r, b))
        y = count(lambda r: hit(r, b) and not hit(r, a))
        return [x, y, binomtest(x, x + y).pvalue if x + y else 1.0]

    return {
        "n": len(rows),
        "empty_refusal": len(rows) - len(B),
        "tree": count(lambda r: r["parent"] == r["predicted"]),
        "tip": arm("tip"),
        "one": arm("one"),
        "base": arm("base"),
        "chosen": arm("chosen"),
        "one_vs_tip": pair("one", "tip"),
        "chosen_vs_one": pair("chosen", "one"),
        "chosen_vs_base": pair("chosen", "base"),
        "chosen_depths": [
            count(lambda r, i=i: len(r["chosen"]["path"]) == i) for i in range(1, 7)
        ],
    }


if __name__ == "__main__":
    p = Path("weave/grips.json")
    if len(sys.argv) > 1:
        directory = Path(sys.argv[1])
        directory.mkdir(parents=True, exist_ok=False)
        with ProcessPoolExecutor(int(sys.argv[2])) as pool:
            data = list(
                pool.map(trial, [(i, directory) for i in range(2336000, 2336064)])
            )
        p.write_text(
            json.dumps(data, default=plain, allow_nan=False, separators=(",", ":"))
            + "\n"
        )
    print(json.dumps(summary(json.loads(p.read_text())), indent=2))
