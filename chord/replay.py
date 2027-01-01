"""Reconstruct the plan from pre-failure observations or replay a delivery arm."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from orbital.policy import start

from .carry import deliver
from .outage import learn, plan
from .planner import empty_model


def instruments(tapes, n, mode):
    names = iter(("free", "guide", "probe"))
    index = 0

    def read(u):
        nonlocal index
        name = next(names, None)
        if name is None:
            block = tapes[mode + "_tape"][index : index + len(u)]
            index += len(u)
        else:
            block = tapes[name]
        np.testing.assert_allclose(block[:, :n], u, rtol=1.0e-5, atol=1.0e-6)
        return block[:, n : 2 * n], block[:, 2 * n : 2 * n + 4], block[:, 2 * n + 4 :]

    return read


def blind(tapes, goal, dead, mode):
    n = (tapes["free"].shape[1] - 7) // 2
    play = instruments(tapes, n, mode)
    learned = learn(n, play, play)
    if not learned:
        return None
    return plan(learned, dead, Rotation.from_rotvec(goal).as_matrix(), mode)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("file", type=Path)
    p.add_argument(
        "--mode",
        default="full",
        choices=["full", "linear", "powered", "world", "random", "local"],
    )
    p.add_argument("--save", type=Path)
    args = p.parse_args()
    mode = args.mode
    outage = mode in ("full", "linear", "powered")
    records = json.loads(
        Path(__file__)
        .with_name("scores.json" if outage else "delivery.json")
        .read_text()
    )
    row = next(r for r in records if r["seed"] == int(args.file.stem))
    goal = np.array(row["goal"])
    with np.load(args.file, allow_pickle=False) as data:
        tape = {k: data[k] for k in ("free", "guide") if k in data}
        if outage:
            replay = blind(tape, goal, np.array(row["dead"]), mode)
            if replay is None:
                print("No model")
                return
            (u, _, R, _), _, calls = replay
            np.testing.assert_allclose(
                u, data[mode + "_command"], rtol=1.0e-4, atol=1.0e-5
            )
            if args.save:
                np.save(args.save, u)
            print(
                f"{calls} virtual trials. Predicted terminal rotation vector {Rotation.from_matrix(R[-1]).as_rotvec()}"
            )
        else:
            tape.update({k: data[k] for k in ("probe", mode + "_tape") if k in data})
            read = instruments(tape, 6, mode)
            prefix = start(6, read, read, lambda: None)
            if prefix is None:
                print("No model")
                return
            _, drives = empty_model(
                prefix[0],
                prefix[1],
                (tape["free"][:, 6:12], tape["free"][:, 12:16], tape["free"][:, 16:]),
                tape["free"][:, :6],
            )
            state, trace, _ = deliver(prefix, drives, goal, read, mode)
            assert state == row[mode]["state"]
            print(f"{state} after {len(trace)} decisions")


if __name__ == "__main__":
    main()
