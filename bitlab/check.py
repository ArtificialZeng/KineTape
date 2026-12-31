"""Independent verifier. Requires only NumPy. No optimization calls."""

import itertools
import json
import math
from collections import Counter
from fractions import Fraction
from pathlib import Path

import numpy as np

from .controller import DATA, diagnose, load

ROOT = Path(__file__).resolve().parents[1]


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def lanes():
    with np.load(ROOT / "results/shared_speeds.npz") as f:
        a = f["following"].reshape(8, 9, 96, 8)
    v = np.empty((65, 96, 64))
    for h in range(65):
        for lane in range(8):
            offset = (h - 1) % 8 + 1 if h and (h - 1) // 8 == lane else 0
            v[h, :, lane * 8 : lane * 8 + 8] = a[lane, offset]
    return v


def replies(v, queries):
    answer = []
    margins = []
    for t, threshold, k in queries:
        require(
            type(t) is int and type(k) is int and 0 <= t < 96 and 0 < k <= 64,
            "invalid query",
        )
        sample = v[:, t, :]
        margins.append(float(np.min(np.abs(sample - threshold))))
        answer.append((sample > threshold).sum(axis=1) < k)
    require(min(margins) > 0.00500000000001, "sensor clearance")
    return np.array(answer, dtype="uint8"), min(margins)


def bound(v):
    """Enumerate all possible nonconstant threshold tests with 5 mm/s clearance."""
    cert = json.loads((DATA / "weights.json").read_text())
    require(all(type(x) is int for row in cert for x in row), "integer weights")
    left, right, w = np.array(cert, dtype=np.int64).T
    require(
        np.all((0 <= left) & (left < right) & (right < 65) & (w > 0) & (w < 10**8)),
        "witness",
    )
    total = int(w.sum())
    maxima = []
    patterns = set()
    for tick in range(96):
        speed = v[:, tick, :]
        values = np.unique(speed)
        best = 0
        for lo, hi in zip(values[:-1], values[1:]):
            if float(hi) - float(lo) < 0.00999999999999:
                continue
            if Fraction(float(hi)) - Fraction(float(lo)) < Fraction(1, 100):
                continue
            counts = (speed > lo).sum(axis=1)
            for k in range(counts.min() + 1, counts.max() + 1):
                bit = counts < k
                patterns.add((bit ^ bit[0]).tobytes())
                best = max(best, int(w @ (bit[left] != bit[right])))
        maxima.append(best)
    cap = max(maxima)
    require(cap > 0, "no separating comparator")
    return dict(
        distinct_splits=len(patterns),
        weight_sum=total,
        largest_cut=cap,
        weighted_pairs=len(w),
        max_by_tick=maxima,
        minimum_fixed_queries=[
            ((2 * e + 1) * total + cap - 1) // cap for e in range(4)
        ],
    )


def volume(n, e):
    return sum(math.comb(n, i) for i in range(e + 1))


def verify_tree(policy, ans, e):
    node, queries = policy
    n = next(n for n in range(30) if 65 * volume(n, e) <= 2**n)
    used = set()
    depths = Counter()

    def walk(node, last, prefix):
        if type(node) is int:
            require(-1 <= node <= 64, "invalid answer")
            depths[len(prefix)] += 1
            return
        require(
            len(node) == 3 and type(node[0]) is int and 0 <= node[0] < len(queries),
            "malformed node",
        )
        q = node[0]
        used.add(q)
        slot = queries[q][0] // 4
        require(last < slot and len(prefix) < n, "noncausal or over budget")
        walk(node[1], slot, prefix + "0")
        walk(node[2], slot, prefix + "1")

    walk(node, -1, "")
    # Use the actual deployment loop, injecting all error sets, including
    # suffix errors beyond an early leaf. No unobserved suffix may alter output.
    lookup = {tuple(x): i for i, x in enumerate(queries)}
    cases = 0
    lengths = Counter()
    for h in range(65):
        for r in range(e + 1):
            for flips in itertools.combinations(range(n), r):
                count = 0

                def ask(t, theta, k):
                    nonlocal count
                    j = lookup[t, theta, k]
                    bit = int(ans[j, h]) ^ (count in flips)
                    count += 1
                    return bit

                prediction = diagnose(ask, policy)
                require(prediction == h, f"failed label {h} flips {flips}")
                lengths[count] += 1
                cases += 1
    require(cases == 65 * volume(n, e) and max(lengths) == n, "unexpected coverage")
    return dict(
        errors=e,
        questions=n,
        patterns_checked=cases,
        transcripts_if_one_less=2 ** (n - 1),
        required_if_one_less=65 * volume(n - 1, e),
        max_used=max(lengths),
        leaves=sum(depths.values()),
        queries_used=len(used),
        query_depths=dict(sorted(lengths.items())),
    )


def verify(replay=None):
    v = lanes()
    y, m = replies(v, load()[1])
    stats = dict(velocity_margin=m, fixed=bound(v))
    if replay is not None:
        with np.load(replay) as f:
            z = f["v"]
        require(z.shape == v.shape and np.isfinite(z).all(), "invalid replay")
        native, m2 = replies(z, load()[1])
        require(np.array_equal(y, native), "native disagreement")
        require(bound(z) == stats["fixed"], "different fixed bound")
        stats.update(
            single_world=dict(
                max_speed_difference=float(np.max(np.abs(v - z))),
                velocity_margin=m2,
                all_query_label_pairs=int(native.size),
            )
        )
        y = native
    stats["adaptive"] = [verify_tree(load(e), y, e) for e in range(4)]
    return stats


if __name__ == "__main__":
    import sys

    print(json.dumps(verify(sys.argv[1] if len(sys.argv) > 1 else None), indent=2))
