"""Replay the sensing and control policy without a simulator or truth arrays."""

import argparse
import json
from pathlib import Path

import numpy as np

from weave.policy import profile

from .direction import measure, pair
from .policy import carry, observe, start, target

MATCHED = ("along", "across", "still")


def replay(tapes, goal, arm):
    index = 0
    commands = iter(
        ["free", "guide", "probe"] + (["approach"] if arm in MATCHED else [])
    )

    def act(u):
        nonlocal index
        key = next(commands, None)
        if key:
            r = tapes[key]
        else:
            r = tapes[arm + "_tape"][index : index + len(u)]
            index += len(u)
        np.testing.assert_allclose(u, r[:, :6], atol=1.0e-7, rtol=1.0e-6)
        return r[:, 6:12], r[:, 12:16], r[:, 16:]

    prefix = start(6, act, act, lambda: None)
    if prefix is None:
        return {"state": "empty"}
    fit = prefix[4]
    ans = {"holder": fit[1], "theta": fit[2]}
    if arm == "probe":
        return ans
    if arm in MATCHED:
        rec, cal, u, raw, fit, _ = prefix
        if not 0.07 < fit[2] < 0.6:
            return {**ans, "state": "range"}
        ob = observe(rec, cal, raw, fit)
        aim, _ = target(rec, raw, fit, ob, goal, 1.21)
        seq = [raw, act(profile(u[-1], aim, 555))]
        raw, fit, _, ob = measure(rec, cal, seq)
        if not 0.07 < fit[2] < 0.6:
            return {**ans, "state": "range"}
        _, J = target(rec, raw, fit, ob, fit[4][-1], 0.0)
        B = ob[3][-1]
        axes = [*pair(J, B), np.zeros(len(aim))]
        wave = 0.1 * np.sin(np.pi * np.minimum(1.0, np.arange(555) / 240.0)) ** 4
        seq.extend(
            act(aim + np.outer(wave, axes[MATCHED.index(arm)])) for _ in range(4)
        )
        _, estimate, _, _ = measure(rec, cal, seq)
        assert len(tapes[arm + "_tape"]) == index
        return {
            **ans,
            "radial": (B / np.linalg.norm(B)).tolist(),
            "position": estimate[4][-1].tolist(),
        }
    state, trace = carry(prefix, goal, act, arm)
    assert len(tapes[arm + "_tape"]) == index + 101
    ans.update(
        state=state,
        decisions=len(trace),
        position=trace[-1]["position"].tolist() if trace else None,
    )
    return ans


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("file", type=Path)
    parser.add_argument(
        "--arm",
        choices=["probe", "aimed", "random", "direct", *MATCHED],
        default="aimed",
    )
    parser.add_argument(
        "--goal",
        type=float,
        nargs=3,
        help="displacement in metres, otherwise read only the published goal for this seed",
    )
    args = parser.parse_args()
    goal = args.goal
    if goal is None and args.arm != "probe":
        rows = json.loads(
            Path(__file__)
            .with_name("direction.json" if args.arm in MATCHED else "scores.json")
            .read_text()
        )
        goal = next(v["goal"] for v in rows if v["seed"] == int(args.file.stem))
    keys = {"approach", "free", "guide", "probe", args.arm + "_tape"}
    with np.load(args.file, allow_pickle=False) as data:
        tape = {k: data[k] for k in keys if k in data}
    print(json.dumps(replay(tape, np.asarray(goal), args.arm), indent=2))
