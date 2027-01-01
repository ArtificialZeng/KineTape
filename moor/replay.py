"""Replay decisions and rescore archived world traces without stepping a simulator."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from catfall.motion import HZ

from .policy import ANGLE, FINAL, GUARD, deliver, discover, pivot
from .report import MODES, rows


def check(arg):
    root, r = arg
    with np.load(root / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False) as z:
        obs = z["obs"]
        commands = []

        def move(u):
            i = sum(map(len, commands))
            commands.append(u)
            return obs[i : i + len(u)]

        hist, action = discover(r["n"], complex(*r["goal"]), r["turn"], move)
        assert len(obs) == sum(map(len, commands))
        for h, k in zip(hist, r["history"], strict=True):
            assert (h["state"], h["index"], h["seconds"]) == (
                k["state"],
                k["index"],
                k["seconds"],
            )
            np.testing.assert_allclose(h.get("risk", 0), k.get("risk", 0), atol=2e-7)
        assert (action is None) == ("placement" not in r)

        t = complex(*r["target"])
        radius = abs(complex(*r["start"]) - complex(*r["center"]))
        np.testing.assert_allclose(radius, r["radius"])
        np.testing.assert_allclose(
            t,
            complex(*r["start"])
            + complex(*r["goal"]) * (complex(*r["start"]) - complex(*r["center"])),
        )

        def score(key, phi, expected):
            path = z[key].astype(float)
            diff = abs(path[:, 1] + 1j * path[:, 2] - t) / radius
            end = slice(-HZ // 4, None)
            err, angle = max(diff[end]), max(abs(path[end, 0] - phi))
            np.testing.assert_allclose(
                [err, angle], [expected["error"], expected["angle"]], atol=1.0e-6
            )
            assert expected["ok"] == bool(err <= FINAL and angle <= ANGLE)
            if key in MODES:
                np.testing.assert_allclose(diff.max(), expected["peak"], atol=1.0e-6)
                assert expected["success"] == bool(
                    r["placement"]["ok"] and expected["ok"] and diff.max() <= GUARD
                )
                assert len(path) == HZ // 4 + len(expected["route"]) * int(7.25 * HZ)
                assert expected["reads"] == (
                    len(path) - HZ // 4 if key == "servo" else len(expected["route"])
                )

        if action is not None:
            np.testing.assert_allclose(
                action.law.cargo, [complex(*v) for v in r["b"]], atol=2e-7
            )

            def follow(cmd, feedback=None):
                # Only the full primary route has a saved reference trace.
                commands.append(cmd)
                return next(yaws)

            yaws = iter(d["to"] for d in r["delivery"])
            delivery = deliver(action, len(obs), follow)
            assert len(delivery) == len(r["delivery"])
            score("delivery", r["phi"], r["placement"])
            yaws = iter(d["to"] for d in r["lift"]["route"])
            log, status = pivot(action, r["turn"], delivery[-1]["to"], follow)
            assert status == r["lift"]["status"]
            np.testing.assert_allclose(
                [p["forecast"] for p in log],
                [p["forecast"] for p in r["lift"]["route"]],
                atol=2.0e-6,
            )
            for key in MODES:
                score(key, r["phi"] + r["turn"], r[key])
            reads = z["feedback"]
            assert len(reads) == r["servo"]["reads"]
            np.testing.assert_array_equal(
                reads[int(7.25 * HZ) - 1 :: int(7.25 * HZ)],
                [p["to"] for p in r["servo"]["route"]],
            )
        np.testing.assert_allclose(np.vstack(commands)[::20], z["refs"], atol=1.0e-5)
    return 1


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("directory", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument(
        "--scores", type=Path, help="override the published score table for a new run"
    )
    args = p.parse_args()
    records = rows() if args.scores is None else json.loads(args.scores.read_text())
    with ProcessPoolExecutor(args.jobs) as pool:
        print(
            sum(pool.map(check, [(args.directory, r) for r in records])),
            "bodies checked",
        )
