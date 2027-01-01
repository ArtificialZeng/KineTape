"""Exercise the sensor-only entry point against archived observations."""

import argparse
from pathlib import Path

import numpy as np

from .contest import perform
from .report import read


def replay(row, folder, pull=False):
    with np.load(folder / f"{row['seed']}.npz", allow_pickle=False) as z:
        if pull:
            stages = [("pull_ref", "pull")]
        else:
            stages = [("u", "a"), ("bridge_ref", "bridge"), ("v", "b")]
            if row["stop"] == "visit":
                stages.append(("visit_ref", "visit_obs"))
            if row["active"]["accepted"]:
                key = row["active"].get("source", "active")
                stages.append((key + "_commands", key + "_obs"))
        commands, readings = [
            np.concatenate([z[a] for a in keys]) for keys in zip(*stages, strict=True)
        ]
        offset = 0

        def respond(ref):
            nonlocal offset
            start = offset
            offset += len(ref)
            np.testing.assert_allclose(
                ref, commands[start:offset], atol=1.0e-8, rtol=1.0e-7
            )
            return readings[start:offset].copy()

        result = perform(commands.shape[1], respond, z["delta"], z["turn"])
        assert offset == len(commands)
        if pull:
            assert result["status"] == "no_pickup"
        else:
            assert result["path"] == row["order"]
            assert result["stop"] == row["stop"]
            assert result["status"] == (
                "sent" if row["active"]["accepted"] else "decline"
            )
        return result["status"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("seeds", nargs="*", type=int, default=[901642, 901606, 901662])
    args = ap.parse_args()
    records = {r["seed"]: r for r in read("duel")}
    for seed in args.seeds:
        print(seed, replay(records[seed], args.folder))
    print("pull", replay(records[args.seeds[0]], args.folder, True))
