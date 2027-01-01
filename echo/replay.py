"""Replay an archived adaptive policy through the motor interface without MuJoCo."""

import argparse
import json
from pathlib import Path

import numpy as np

from .policy import perform
from .report import HERE


def replay(folder, row, pull=False):
    with np.load(folder / (row["name"] + ".npz"), allow_pickle=False) as z:
        if pull:
            keys = [("pull_ref", "pull")]
            expected = "no model"
        else:
            keys = [("u", "a"), ("bridge_ref", "bridge"), ("v", "b")]
            if "obs" in z:
                keys.append(("ref", "obs"))
            expected = row["echo"]["status"]
            if expected == "sent":
                keys.append(("cmd", "final"))
        commands, obs = [
            np.concatenate([z[k] for k in names]) for names in zip(*keys, strict=True)
        ]
        cursor = 0

        def read(ref):
            nonlocal cursor
            end = cursor + len(ref)
            np.testing.assert_allclose(ref, commands[cursor:end], rtol=1e-7, atol=1e-8)
            y = obs[cursor:end].copy()
            cursor = end
            return y

        result = perform(row["n"], read, z["delta"], z["turn"])
        assert cursor == len(commands)
        assert result["status"] == expected, (result, expected)
        if expected == "sent":
            np.testing.assert_allclose(result["q"], z["echo_end"], atol=1e-8)
        return expected, cursor


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument(
        "names", nargs="*", default=["1831401-1", "1831400-0", "1823212-0", "1590715-0"]
    )
    args = ap.parse_args()
    rows = {r["name"]: r for r in json.loads((HERE / "scores.json").read_text())}
    for name in args.names:
        print(name, *replay(args.folder, rows[name]))
    print("pull", *replay(args.folder, rows[args.names[0]], True))
