"""Sharp risk diameter given all positioned k-window laws of local responses."""

from collections import Counter
from fractions import Fraction

import numpy as np


def windows(plans, k):
    n = len(plans[0])
    return [
        Counter(tuple(map(int, p[i : i + k])) for p in plans) for i in range(n - k + 1)
    ]


def first(H, plan):
    t = H[np.arange(len(H)), plan[:-1], plan[1:]]
    return int(t[t >= 0].min()) if (t >= 0).any() else -1


def pack(H, k):
    """Longest sequence of cluster starts. State = current action and
    min(k-2, number of consecutive clean edges). O(n*k*D**2)."""
    n, d, _ = H.shape
    if not 2 <= k <= n + 1:
        raise ValueError(k)
    limit = k - 2
    score = np.full((limit + 1, d), -(10**6), dtype=int)
    score[limit] = 0
    prev = []
    for h in H:
        safe = h < 0
        parent = np.full_like(score, -1)
        nxt = np.full_like(score, -(10**6))
        for r, v in enumerate(score):
            for allowed, out, gain in [
                (safe, min(limit, r + 1), 0),
                (~safe, 0, int(r == limit)),
            ]:
                choices = np.where(allowed, v[:, None] + gain, -(10**6))
                best = choices.max(axis=0)
                pick = best > nxt[out]
                parent[out, pick] = r * d + choices.argmax(axis=0)[pick]
                nxt[out, pick] = best[pick]
        score = nxt
        prev.append(parent)
    end = int(score.argmax())
    path = [end % d]
    for layer in reversed(prev):
        end = int(layer.flat[end])
        path.append(end % d)
    return int(score.max()), path[::-1]


def extremal(H, k):
    if (H.diagonal(axis1=1, axis2=2) >= 0).any():
        raise ValueError("constant extensions must be safe for this construction")
    m, path = pack(H, k)
    if not m:
        return [path], [path]
    bad = [H[i, a, b] >= 0 for i, (a, b) in enumerate(zip(path, path[1:]))]
    starts = [i for i, x in enumerate(bad) if x and not any(bad[max(0, i - k + 2) : i])]
    low = [path]
    high = []
    carry = path
    for i in starts[1:]:
        # Stitch through a common safe overlap [j,i] of k-1 agents.
        j = i - k + 2
        bridge = [path[j]] * j + path[j : i + 1] + [path[i]] * (len(path) - i - 1)
        low.append(bridge)
        high.append(carry[: i + 1] + bridge[i + 1 :])
        carry = bridge[: i + 1] + carry[i + 1 :]
    high.append(carry)
    assert len(low) == m and windows(low, k) == windows(high, k)
    assert sum(first(H, p) >= 0 for p in low) == 1 and all(
        first(H, p) >= 0 for p in high
    )
    return low, high


def diameter(H, k):
    m, _ = pack(H, k)
    return Fraction(max(0, m - 1), max(1, m))
