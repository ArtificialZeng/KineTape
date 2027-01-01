"""Replay commands with archived encoder observations through the deployed interface."""

import argparse
import json
from pathlib import Path

import numpy as np

from .policy import perform
from .report import HERE


def replay(folder, r, key):
    with np.load(folder / f"{r['seed']}.npz", allow_pickle=False) as z:
        if key == "pull":
            keys = [("pull_ref", "pull")]
            expected = "no model"
        else:
            keys = [("u", "a"), ("bridge_ref", "bridge"), ("v", "b")]
            if key + "_ref" in z:
                keys.append((key + "_ref", key + "_obs"))
            expected = r[key]["status"]
            if r[key]["active"]["sent"]:
                keys.append((key + "_active_cmd", key + "_active_final"))
                expected = "sent"
        commands, obs = [
            np.concatenate([z[k] for k in names]) for names in zip(*keys, strict=True)
        ]
        cursor = 0

        def response(ref):
            nonlocal cursor
            end = cursor + len(ref)
            np.testing.assert_allclose(ref, commands[cursor:end], rtol=1e-7, atol=1e-8)
            data = obs[cursor:end].copy()
            cursor = end
            return data

        result = perform(r["n"], response, z["delta"], z["turn"])
        assert cursor == len(commands)
        assert result["status"] == expected, (expected, result)
        if expected == "sent":
            np.testing.assert_allclose(result["q"], z[key + "_active_end"], atol=1e-8)
        return result["status"], cursor


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("seeds", nargs="*", type=int, default=[1570839, 1570924, 1590700])
    args = ap.parse_args()
    rows = {r["seed"]: r for r in json.loads((HERE / "scores.json").read_text())}
    for seed in args.seeds:
        for key in ("slow", "fast"):
            print(seed, key, *replay(args.folder, rows[seed], key))
    print("pull", *replay(args.folder, rows[args.seeds[0]], "pull"))
