"""Falsification case. Change the braking delay while keeping decisions fixed."""

import json
import sys
from pathlib import Path

import numpy as np

from .transfer_stop import simulate


def sweep():
    params = 74, np.full((8, 7), 0.70), 0.48, 1.0
    results = []
    for lag in range(12, 21):
        first = [None] * 3
        gaps, contact, travel = simulate(params, 0, [1], lag=lag, first=first)
        results.append(
            dict(
                lag_ms=lag * 40,
                first_contacts=first,
                first_gap_m=float(gaps[0, 0]),
                contacts=contact[0].tolist(),
                travel=travel[0].tolist(),
            )
        )
    return results


if __name__ == "__main__":
    Path(sys.argv[1]).write_text(json.dumps(sweep(), indent=2) + "\n")
