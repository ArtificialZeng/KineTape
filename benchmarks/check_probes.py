"""Verify two max-min certificates from frozen velocity histories with only NumPy.

No optimizer, native extension, MuJoCo, or simulation module is imported. We
treat binary64 velocities as exact reals and require 1/100 m/s clearance.
"""

import json
from fractions import Fraction
from itertools import combinations
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "results"
SINGLE = [
    (0, 51, 2),
    (5, 44, 3),
    (7, 62, 2),
    (9, 24, 1),
    (9, 44, 1),
    (10, 44, 1),
    (11, 43, 1),
    (13, 41, 3),
    (20, 50, 5),
    (21, 40, 3),
    (22, 31, 1),
    (24, 44, 3),
    (24, 54, 2),
    (26, 46, 1),
    (36, 61, 3),
]
DOUBLE = [((0, 1), (1, 47), 1), ((47, 60), (59, 60), 1)]
GAP = Fraction(1, 100)


def require(test, message):
    if not test:
        raise ValueError(message)


def domain(n, k):
    return [s for size in range(k + 1) for s in combinations(range(n), size)]


def histogram(rows):
    hist = np.zeros(rows.shape[1] + 1, dtype=np.int64)
    for i, a in enumerate(rows[:-1]):
        hist += np.bincount(
            np.count_nonzero(rows[i + 1 :] != a, axis=1), minlength=len(hist)
        )
    return hist


def verify(name, root=ROOT):
    shared = name == "shared"
    labels = domain(64, 1 if shared else 2)
    cases = domain(8, 1 if shared else 2)
    b = json.loads((root / f"{name}_book.json").read_text())
    require([tuple(s) for s in b["hypotheses"]] == labels, "wrong labels")
    a = np.array(b["schedule"])
    require(a.shape == (24, 64) and np.isin(a, [0, 1]).all(), "invalid schedule")
    require(
        (a.reshape(6, 4, 64).sum(1) == 2).all()
        and (a.reshape(24, 8, 8).sum(2) == 4).all(),
        "unbalanced commands",
    )
    if shared:
        codes, inv, freq = np.unique(
            a.T, axis=0, return_inverse=True, return_counts=True
        )
        require(
            len(codes) == 8 and (freq == 8).all(), "expected eight equally reused codes"
        )
        lanes = inv.reshape(8, 8).tolist()
        edges = {(i, j) for lane in lanes for i, j in zip(lane, lane[1:] + [-1])}
        require(len(edges) == 64, "repeated directed neighborhood")
    with np.load(root / f"{name}_speeds.npz", allow_pickle=False) as bundle:
        v = bundle["following"]
        solo = bundle["isolated"]
        require(np.array_equal(a, bundle["schedule"]), "different commands")
    require(
        v.shape == (8, len(cases), 24, 4, 8)
        and solo.shape == (2, 64, 24, 4)
        and np.isfinite(v).all()
        and np.isfinite(solo).all(),
        "invalid speed samples",
    )
    rows = np.array(
        [
            [
                cases.index(tuple(i % 8 for i in h if i // 8 == lane))
                for lane in range(8)
            ]
            for h in labels
        ]
    )
    ticks = np.asarray(b["sample_ticks"])
    thresholds = np.asarray(b["thresholds"])
    require(
        ticks.shape == thresholds.shape == (24,)
        and ticks.dtype.kind in "iu"
        and np.isin(ticks, range(1, 5)).all(),
        "bad observation times",
    )
    x = v[:, :, np.arange(24), ticks - 1, :]
    cols = (x > thresholds[None, None, :, None]).sum(-1)
    counts = cols[np.arange(8), rows].sum(1)
    require(
        (counts[0] == 32).all() and np.array_equal(counts, b["counts"]), "wrong counts"
    )
    margin = np.abs(x - thresholds[None, None, :, None]).min()
    require(margin > 0.010000000000001, "insufficient speed margin")
    off = (solo[:, :, np.arange(24), ticks - 1] > thresholds).astype(int)
    diff = off[1] - off[0]
    isolated = np.stack([off[0].sum(0) + diff[list(h)].sum(0) for h in labels])
    if shared:
        require(
            np.array_equal(
                isolated, json.loads((root / "shared_solo.json").read_text())
            ),
            "bad control data",
        )
        require(
            np.array_equal(
                (a.T[:, None, :] == a.T[None, :, :]).all(2),
                (isolated[1:, None, :] == isolated[None, 1:, :]).all(2),
            ),
            "control classes differ from input classes",
        )
    else:
        u, w = labels.index((5, 61)), labels.index((34, 46))
        require(
            np.array_equal(isolated[u], isolated[w])
            and np.count_nonzero(counts[u] != counts[w]) == 9,
            "missing collision control",
        )
    hist = histogram(counts)
    d = int(np.flatnonzero(hist)[0])
    # For any candidate sampler, d * sum(weights) <= weighted pair distance.
    # Bound that sum independently in every slot, even for real thresholds.
    witness = [((i,), (j,), w) for i, j, w in SINGLE] if shared else DOUBLE
    left, right, weights = map(
        np.array, zip(*[(labels.index(i), labels.index(j), w) for i, j, w in witness])
    )
    bound = []
    for t in range(24):
        best = -1
        for k in range(4):
            speed = v[:, :, t, k, :]
            sorted_values = list(map(float, np.unique(speed)))
            for lo, hi in zip(sorted_values, sorted_values[1:]):
                # The only possible 32-healthy splits are internal gaps.
                # Comparing to lo realizes the entire interval [lo,hi).
                if Fraction(hi) - Fraction(lo) < 2 * GAP:
                    continue
                per_lane = (speed > lo).sum(-1)
                if per_lane[:, 0].sum() != 32:
                    continue
                measured = per_lane[np.arange(8), rows].sum(1)
                best = max(best, int(weights @ (measured[left] != measured[right])))
        require(best >= 0, "slot has no feasible threshold")
        bound.append(best)
    denominator = int(weights.sum())
    require(
        sum(bound) // denominator == d == (7 if shared else 4),
        "upper and lower bounds differ",
    )
    return dict(
        protocol=name,
        labels=len(labels),
        pairs=int(hist.sum()),
        d_min=d,
        min_margin=float(margin),
        distance_histogram=hist.tolist(),
        upper_by_slot=bound,
        upper_numerator=sum(bound),
        upper_denominator=denominator,
        distinct_single_signatures_without_feedback=len(
            np.unique(isolated[1:65], axis=0)
        ),
        distinct_single_signatures_with_feedback=len(np.unique(counts[1:65], axis=0)),
    )


if __name__ == "__main__":
    print(json.dumps([verify(name) for name in ("shared", "probe")], indent=2))
