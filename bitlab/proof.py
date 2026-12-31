"""Certificate for the action problem, independent of the synthesis program.

A lower bound needs only the 56 non-tail hypotheses. We allow all feasible
tests including constants and both output conventions (complementing a
test just exchanges the children). A test must be admissible globally.
"""

import json
from fractions import Fraction
from functools import lru_cache

import numpy as np

from .check import replies, require, verify_tree, volume
from .controller import DATA, guard, load

LIVE = sum(1 << h for h in range(65) if h % 8)
ALL = (1 << 65) - 1


def tests(v):
    # Treat doubles as exact rationals at the comparison boundary. For speed
    # clearance 1/200, adjacent levels must differ by at least 1/100.
    groups = []
    for slot in range(24):
        splits = {0}
        for t in range(4 * slot, 4 * slot + 4):
            x = v[:, t, :]
            levels = np.unique(x)
            for j in np.flatnonzero(np.diff(levels) > 0.0099999999999):
                lo, hi = map(float, levels[j : j + 2])
                if Fraction(hi) - Fraction(lo) < Fraction(1, 100):
                    continue
                counts = (x > lo).sum(-1)
                for k in range(int(counts.min()) + 1, int(counts.max()) + 1):
                    bits = sum(1 << int(h) for h in np.flatnonzero(counts < k))
                    splits.add(min(bits, ALL ^ bits))
        groups.append(sorted(splits))
    return groups


def fixed(groups):
    pairs = json.loads((DATA / "lane-weights.json").read_text())
    require(
        all(
            0 < i < j < 65
            and i % 8
            and j % 8
            and i // 8 != j // 8
            and w > 0
            and type(w) is int
            for i, j, w in pairs
        ),
        "invalid action witness",
    )
    total = sum(w for _, _, w in pairs)

    def cut(mask):
        return sum(w for i, j, w in pairs if (mask >> i ^ mask >> j) & 1)

    best = [max(map(cut, slot)) for slot in groups]
    require(sum(best) < 7 * total, "invalid fixed impossibility certificate")
    return dict(
        pairs=len(pairs), sum_required=7 * total, max_weight=sum(best), by_slot=best
    )


def adaptive(groups, depth=6):
    # S[i] holds labels that still tolerate i wrong answers.
    # Remaining r bits can encode at most 2**r continuations.
    volumes = [[volume(r, e) for e in range(4)] for r in range(16)]

    def fits(s, r):
        return sum(m.bit_count() * w for m, w in zip(s, volumes[r])) <= 1 << r

    @lru_cache(None)
    def survives(s, t, r, k):
        if not fits(s, r):
            return False
        if k == 0 or sum(x.bit_count() for x in s) <= 1:
            return True
        if r == 0:
            return False
        # Allow jumping to any later slot. The effective remaining budget
        # shrinks when fewer slots than questions remain, even on short paths.
        for slot in range(t, len(groups)):
            d = min(r - 1, len(groups) - slot - 1)
            for mask in groups[slot]:
                a = tuple((u & mask) | (v & ~mask) for u, v in zip(s, (*s[1:], 0)))
                if not fits(a, d):
                    continue
                b = tuple((u & ~mask) | (v & mask) for u, v in zip(s, (*s[1:], 0)))
                if (
                    fits(b, d)
                    and survives(a, slot + 1, d, k - 1)
                    and survives(b, slot + 1, d, k - 1)
                ):
                    return True
        return False

    possible = survives((0, 0, 0, LIVE), 0, 15, depth)
    require(not possible, "prefix test inconclusive")
    return dict(
        rejected_budget=15, prefix_depth=depth, states=survives.cache_info().misses
    )


def verify():
    records = json.loads((DATA / "stop.json").read_text())
    rows = records["rows"]
    require(len(rows) == 65, "missing simulation states")
    common = json.loads((DATA / "common.json").read_text())
    require(len(common) == 65, "missing common-floor replays")
    discrepancy = 0.0
    totals = [[] for _ in range(3)]
    for h, r in enumerate(rows):
        cmd = guard(h)
        require(
            r["command"] == cmd and r["label"] == h and len(r["trials"]) == 58,
            "action table",
        )
        allowed = [i for i, (hits, travel) in enumerate(r["trials"][:57]) if hits == 0]
        require(
            allowed == ([cmd] if h % 8 else list(range(57))),
            "unexpected contact pattern",
        )
        require(
            common[h]["label"] == h and common[h]["command"] == cmd,
            "common-floor command",
        )
        for j, idx in enumerate((0, cmd, 57)):
            c, x = r["trials"][idx]
            c1, x1 = common[h]["trials"][j]
            require(
                (c == 0) == (c1 == 0) == (j != 0 or h % 8 == 0),
                "different contact outcome",
            )
            totals[j].append(x1)
            discrepancy = max(discrepancy, abs(x1 - x))
    with np.load(DATA / "stop.npz") as z:
        v = z["v"]
    policy = load(3)
    y, m = replies(v, policy[1])
    info = verify_tree(policy, y, 3)
    groups = tests(v)
    # Recompute the restricted lower bound also from the monolithic velocities.
    with np.load(DATA / "physical.npz") as z:
        require(groups == tests(z["v"]), "different sets of admissible comparisons")
    a, b, c = map(float, np.mean(totals, axis=1))
    return dict(
        status="pass",
        critical_labels=LIVE.bit_count(),
        adaptive_lower=adaptive(groups),
        fixed_impossibility=fixed(groups),
        adaptive_upper=info["questions"],
        checked_corruptions=info["patterns_checked"],
        margin=m,
        lane_action_trials=65 * 58,
        common_floor_trials=65 * 3,
        with_contacts=[56, 0, 0],
        fleet_approach_m=[a, b, c],
        max_travel_disagreement_m=discrepancy,
        fraction_of_uniform_penalty_saved=(b - c) / (a - c),
    )


if __name__ == "__main__":
    print(json.dumps(verify(), indent=2))
