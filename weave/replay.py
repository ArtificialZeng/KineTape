"""Decision replay from an NPZ on NumPy and SciPy alone."""

import json
import sys
from pathlib import Path

import numpy as np

from .choose import choose
from .policy import body, deliver, install


def replay(path):
    grip = path.stem.startswith("grip-")
    seed = int(path.stem.split("-")[1])
    file = Path(__file__).with_name("grips.json" if grip else "scores.json")
    row = next(d for d in json.loads(file.read_text()) if d["seed"] == seed)
    with np.load(path, allow_pickle=False) as tape:

        def stream(name):
            u, q, att, a = [tape[name + "_" + k] for k in ("u", "q", "att", "a")]
            i = 0

            def play(command):
                nonlocal i
                block = slice(i, i + len(command))
                np.testing.assert_allclose(command, u[block], atol=1.0e-7)
                i += len(command)
                return q[block], att[block], a[block]

            return play, lambda: i == len(q)

        play, done = stream("empty")
        n = tape["empty_u"].shape[1]
        empty = body(n, play)
        assert done()
        if empty is None:
            assert "predicted" not in row
            return "withheld before pickup"
        model, bias, _ = empty
        np.testing.assert_array_equal(model[0], row["predicted"])
        goal = np.array(row["goal"])
        if grip:
            port, _ = choose(
                tuple(tape["empty_" + k] for k in ("q", "att", "a")), model
            )
            assert port == row["chosen"]["mount"]
        seen = set()
        for arm in ["tip", "one", "base", "chosen"] if grip else ["early", "late"]:
            expected = row[arm]
            name = expected.get("record", arm)
            if name in seen:
                continue
            seen.add(name)
            play, done = stream(name)
            setup, track = install(model, bias, play, goal if arm == "early" else None)
            assert len(track) == len(expected["history"])
            if setup is None:
                assert done() and expected["status"] == "load"
                continue
            np.testing.assert_allclose(setup[0][1], expected["theta"], atol=1.0e-8)
            status, trace = deliver(model, setup, goal, play, bias)
            assert done() and status == expected["status"]
            np.testing.assert_allclose(
                trace[-1][1], expected["trace"][-1][1], atol=1.0e-7
            )
        return "matched"


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        print(arg, replay(Path(arg)))
