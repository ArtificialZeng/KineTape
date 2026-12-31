"""Offline policy synthesis from anonymous score tables. No new simulation."""

import json
import random
from pathlib import Path

from .synthesis import Menu, lookup


def shuffle_menu(seed=51, m=8, position=6, require_terms=True):
    # Centinewtons. Key 0 is the gate and key m+1 a zero constant *before* shuffling.
    rng = random.Random(seed)
    keys = list(range(m + 2))
    rng.shuffle(keys)
    j = keys.index(position)
    keys[0], keys[j] = keys[j], keys[0]
    box = [None] * (m + 2)
    box[keys[0]] = (290, 290 + 120 * (m - 1))
    box[keys[-1]] = (0, 0)
    raw = []
    for j in range(m):
        box[keys[j + 1]] = (-20, 20)
        for test in [False, True]:
            row = {keys[0]: 690 - 60 * j, keys[j + 1 if test else -1]: 1000 + 60 * j}
            raw.append((row, j, test))
    rng.shuffle(raw)
    return (
        Menu([r for r, _, _ in raw], box, require_terms=require_terms),
        keys,
        [(k, t) for r, k, t in raw],
    )


def replay():
    root = Path(__file__).parent
    records = json.loads((root / "data/stations.json").read_text())
    roots = []
    for pos in range(10):
        anonymous, labels, _ = shuffle_menu(51 + pos, position=pos, require_terms=False)
        plain = anonymous.solve()
        assert plain["first"] == labels[0]
        roots.append(plain["first"])
    menu, keys, actions = shuffle_menu()
    plan = menu.solve()
    assert plan is not None and plan["depth"] == 2
    first = plan["first"]
    assert first == keys[0]
    routed = matched = stopped = matches_score = 0
    for row in records:
        x = max(menu.box[first][0], min(menu.box[first][1], row["estimate"] * 400))
        mode, idx = lookup(plan, x)
        readings = {first: x}
        if mode == "read":
            j = keys.index(idx) - 1
            routed += int(j == row["routed"])
            readings[idx] = 400 * row["arms"]["all"]["obs"][str(j)]
            idx = menu.winner(readings)
        else:
            stopped += int(row["routed"] is None)
        a = actions[idx]
        matched += int(list(a) == row["arms"]["all"]["pick"])
        v = [0] * len(keys)
        for k, value in zip(keys, [row["g"], *row["x"], 0], strict=True):
            v[k] = 400 * value
        cost = max(v[i] + p for i, p in menu.rows[idx].items()) / 400
        matches_score += int(
            abs(cost - row["best_N"] - row["arms"]["all"]["excess_N"]) < 1e-8
        )
    return {
        "seed": 51,
        "unconstrained_first_ids": roots,
        "first_anonymous_id": first,
        "depth": plan["depth"],
        "cells": len(plan["table"]),
        "same_second": routed,
        "same_stop": stopped,
        "same_action_as_full": matched,
        "same_score_as_full": matches_score,
        "count": len(records),
        "policy": plan,
    }


if __name__ == "__main__":
    result = replay()
    (Path(__file__).parent / "data/anonymous.json").write_text(
        json.dumps(result, indent=2) + "\n"
    )
    print({k: v for k, v in result.items() if k != "policy"})
