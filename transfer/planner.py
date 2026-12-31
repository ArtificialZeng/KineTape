"""Pick a task-sufficient assignment before the shift using the old matrix only."""

from itertools import groupby, product

import numpy as np

from carried.trial import D, H, M
from relay.experiment import DT

from .motion import offsets, profiles, roles
from .trial import HALF


def choices(old, target):
    L = int(len(old) ** 0.5)
    group = roles(L)[:L]
    base = offsets(L, "coded")
    phases = profiles(np.linspace(0.0, 1.0, HALF + 1))
    out = []
    for side, columns in groupby(range(L), key=lambda j: group[j]):
        cols = list(columns)
        ids = np.arange(L * L).reshape(L, L)[:, cols].ravel()
        need = np.any(np.ptp(target[ids].astype(int).reshape(L, -1), axis=1))
        C = old[np.ix_(ids, ids)]
        constant = H * (old[ids].sum(1) - C.sum(1))
        options = []
        for pair in product(
            sorted(set(base[group == side].tolist())), repeat=len(cols)
        ):
            c = ((np.arange(L)[:, None] + pair) % 3).ravel()
            x = H * (phases if side else phases[::-1])[:, c]
            dx = np.diff(x, axis=0)
            v = dx / DT
            acc = np.diff(v, axis=0, prepend=np.zeros_like(v[:1])) / DT
            force = x[:-1] @ C + constant + D * v + M * acc
            predicted = float(np.maximum(0.0, force * dx).sum())
            options.append((pair, predicted))
        out.append((bool(side), tuple(cols), bool(need), options))
    return out


def plan(L, table, objective):
    """Multiple-choice dynamic programming. Exact for this finite proxy."""
    g = roles(L)[:L]
    base = offsets(L, "coded")
    result = np.empty(L, dtype=int)
    total = 0.0
    for side in (False, True):
        capacity = tuple(np.bincount(base[g == side], minlength=3))
        dp = {(0, 0, 0): (0.0, ())}
        for b, cols, need, options in table:
            if side != b:
                continue
            step = {}
            for p, cost in options:
                if (objective == "full" or (objective == "goal" and need)) and len(
                    set(p)
                ) != len(p):
                    continue
                counts = np.bincount(p, minlength=3)
                for hist, (prev, decision) in dp.items():
                    key = tuple(hist + counts)
                    if any(k > v for k, v in zip(key, capacity)):
                        continue
                    candidate = (cost + prev, decision + p)
                    if key not in step or candidate < step[key]:
                        step[key] = candidate
            dp = step
        value, decisions = dp[capacity]
        result[g == side] = decisions
        total += value
    return tuple(map(int, result)), total
