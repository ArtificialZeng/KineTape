"""Verify the public controller's calls on one example of each recorded decision."""

import argparse
from pathlib import Path

import numpy as np

from .agent import perform
from .report import read


def replay(folder, row, mode, expected):
    with np.load(folder / f"{row['seed']}.npz") as x:
        if mode == "pull":
            refs, y = x["pull_ref"], x["pull"]
        else:
            refs = [x["u"], x["bridge_ref"], x["v"]]
            y = [x["a"], x["bridge"], x["b"]]
            if row["decision"] == "visit":
                refs.append(x["intermediate_ref"])
                y.append(x["intermediate_obs"])
            if row["commit"]:
                refs.append(x["commands"][-1500:])
                y.append(x["obs"])
            refs, y = np.concatenate(refs), np.concatenate(y)
    offset = 0

    def read_port(u):
        nonlocal offset
        prev = offset
        offset += len(u)
        assert offset <= len(refs)
        np.testing.assert_allclose(refs[prev:offset], u, rtol=1e-7, atol=1e-9)
        return y[prev:offset].copy()

    out = perform(refs.shape[1], row["height"], read_port)
    assert offset == len(refs) and out["status"] == expected
    print(row["seed"], mode, offset, expected)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    folder = ap.parse_args().folder
    rows = {r["seed"]: r for r in read("boundary")}
    replay(folder, rows[520300], "pull", "no_pickup")
    for seed, status in [
        (520300, "sent"),
        (520301, "outside_fitted_reach"),
        (520309, "unknown"),
        (520305, "sent"),
        (520326, "insufficient"),
    ]:
        replay(folder, rows[seed], "load", status)
