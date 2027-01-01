"""Estimate one unknown shared uniform half-width from a stationary grip pause."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

DELTA = 1.0e-4
CAP = 0.003


def halfwidth(still):
    n, c = still.shape
    # Range CDF for n uniforms, and the maximum across c independent channels.
    b = brentq(
        lambda x: x ** (n - 1) * (n - (n - 1) * x) - DELTA ** (1.0 / c), 0.0, 1.0
    )
    return min(CAP, 0.5 * np.ptp(still, axis=0).max() / (b - 1.0e-11) + 1.0e-10)


def trial(args):
    from .study import run

    return run(args, halfwidth)


def main(dest):
    dest.mkdir(parents=True, exist_ok=False)
    cases = [
        (
            133000 + i,
            float(0.003 * 2 ** (-np.random.default_rng(52241 + i).uniform(0.25, 3.0))),
            800,
            dest,
        )
        for i in range(48)
    ]
    with ProcessPoolExecutor(5) as pool:
        rows = list(pool.map(trial, cases))
    (dest / "calibrated.json").write_text(
        json.dumps(rows, indent=1, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("destination", type=Path)
    main(p.parse_args().destination)
