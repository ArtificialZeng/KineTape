"""Check a balanced 24-test design for a one-follower counting law."""

import argparse
import json
from itertools import combinations

import numpy as np

from .check_probes import histogram, require

# Feasible 0/1 selection from the 70 balanced rows, then partitioned into
# blocks of four. Any ordering gives the same one-follower distance.
WORDS = """
11110000 10111000 01000111 00001111
11100100 10010101 01011010 00101011
11001010 10001101 01110001 00110110
11001001 11000110 00111010 00110101
10100110 10011100 01101001 01010011
10100011 10010011 01101100 01011100
"""


def layout(q):
    if q < 4 or q % 2:
        raise ValueError("expected an even number of types >= 4")
    path = [0] + [((i + 1) // 2 if i % 2 else -i // 2) for i in range(1, q)]
    return (np.arange(q)[:, None] + np.array(path)) % q


def signatures(inputs):
    t, q = inputs.shape
    words = [np.zeros(t, dtype=int)]
    for lane in layout(q).tolist():
        for i, j in zip(lane, lane[1:] + [None]):
            words.append(inputs[:, i] * (1 + (inputs[:, j] if j is not None else 0)))
    return np.array(words)


def check():
    b = np.array([list(map(int, row)) for row in WORDS.split()])
    require(
        b.shape == (24, 8)
        and (b.sum(1) == 4).all()
        and (b.reshape(6, 4, 8).sum(1) == 2).all(),
        "budget",
    )
    dist = histogram(signatures(b))
    # A slot separates exactly 4*3 of the 8*7 ordered tail-vs-follower pairs.
    d = int(np.flatnonzero(dist)[0])
    require(d == 24 * 4 * 3 // (8 * 7) == 5, "distance is not tight")
    for q in (4, 6, 8, 10):
        cells = {
            (i, j)
            for lane in layout(q).tolist()
            for i, j in zip(lane, lane[1:] + [None])
        }
        require(
            len(cells) == q * q and all(i != j for i, j in cells), "nonunique adjacency"
        )
        full = np.array(
            [[int(i in h) for i in range(q)] for h in combinations(range(q), q // 2)]
        )
        minimum = int(np.flatnonzero(histogram(signatures(full)))[0])
        require(minimum == len(full) * (q - 2) // (4 * (q - 1)), "complete design")
    return b


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--simulate", action="store_true")
    args = p.parse_args()
    b = check()
    result = {"local_distance": 5, "upper_bound": 5}
    if args.simulate:
        from examples.probe_motion import library, readings, run, schedule, speeds
        from kinetape.probe import design

        z, _ = run(b[:, layout(8).flatten()], gap=0.70)
        v = speeds(z)
        c, m = library(v)
        best = design(c[:65], m[:, 0].astype(int), m[:, 3], batch=500)
        fixed = readings(v, np.full(24, 0.60), np.full(24, 4))
        result.update(
            physical_fixed=int(np.flatnonzero(histogram(fixed[:65]))[0]),
            physical_tuned=best.distance,
            original_local=int(
                np.flatnonzero(histogram(signatures(schedule(74)[:, :8])))[0]
            ),
            physical_observations=m[list(best.columns), :3].tolist(),
        )
    print(json.dumps(result, indent=2))
