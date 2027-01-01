"""Replay the published transducer records without access to MuJoCo."""

import sys
from pathlib import Path

import numpy as np

from . import outcomes, report
from .policy import LOOKS, perform
from .refit import perform_refit, plan
from .signal import COUNT


class Tape:
    def __init__(self, path, row):
        self.y = np.load(
            path / f"{row['seed']}-{row['family']}.npy", allow_pickle=False
        )
        assert self.y.shape == (2 * (COUNT + 1),)
        assert np.all(np.isfinite(self.y))
        self.cursor = 0
        self.last = None

    def read(self, commands):
        self.last = commands[-1, 0, 1:]
        start = self.cursor
        self.cursor += len(commands)
        return self.y[start : self.cursor]

    def verify(self, q):
        assert self.cursor == len(self.y)
        np.testing.assert_allclose(self.last, q, atol=1.0e-7, rtol=1.0e-5)


def replay(path):
    first = report.rows()
    second = outcomes.rows()
    for row in first:
        tape = Tape(path, row)
        h = perform(row["n"], complex(*row["goal"]), row["sigma"], tape.read)
        assert [(s[0], s[1]) for s in h] == [
            (k["count"], k["state"]) for k in row["looks"]
        ]
        tape.verify(row["action"])
    for row in second:
        tape = Tape(path, row)
        goal = complex(*row["goal"])
        if row["retrospective"]:
            state, _, _ = plan(
                row["n"], tape.y[: COUNT + 1 + LOOKS[-1]], row["sigma"], goal
            )
        else:
            state, _, _ = perform_refit(row["n"], goal, row["sigma"], tape.read)
            tape.verify(row[state]["action"] if "error" in row else 0)
        assert row["state"] == state, row["seed"]
    print(
        len(first),
        "original and",
        len(second),
        "follow-up decisions including retrospective proposals",
    )


if __name__ == "__main__":
    replay(Path(sys.argv[1]))
