"""Deploy a policy compiled before any motion from an anonymous menu."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .fixture import G0, X0, Fixture
from .route import CENTERS, DELTA, TOL, M, P, Q, scores
from .synthesis import Menu, lookup


def design(seed):
    rng = np.random.default_rng(79 * seed)
    keys = rng.permutation(M + 2).tolist()
    q = np.rint(100 * Q).astype(int) + rng.integers(-9, 10, M)
    selected = sorted(rng.choice(M, size=rng.integers(5, 9), replace=False).tolist())
    fallback = seed % 2 == 0
    raw = []
    for i in selected:
        for t in [True, False] if fallback else [True]:
            r = {keys[0]: round(P[i] * 100), keys[1 + i if t else -1]: int(q[i])}
            raw.append((r, i, t))
    rng.shuffle(raw)
    box = [None] * (M + 2)
    for k, b in zip(keys, [(290, 1130)] + [(-20, 20)] * M + [(0, 0)], strict=True):
        box[k] = b
    return (
        q / 100,
        keys,
        [e[0] for e in raw],
        box,
        [(s, t) for _, s, t in raw],
        fallback,
    )


def run(seed, complete=False):
    q, keys, rows, box, actions, fallback = design(seed)
    # No key permutation, mechanical state, or station type goes to solve().
    menu = Menu(rows, box, require_terms=True)
    plan = menu.solve()
    plain = Menu(rows, box).solve()
    extend = complete and plan is None
    if extend:
        if fallback:
            raise ValueError("use the no-reference branch")
        relaxed = Menu(rows, box, require_terms=True, defer=1)
        policy = relaxed.solve()
        if policy is None:
            raise ValueError("no deferred policy")
    rng = np.random.default_rng(1981 * seed)
    g = rng.uniform(CENTERS.min(), CENTERS.max())
    x = rng.uniform(-DELTA, DELTA, M)
    if complete and seed < 81024:
        stations = sorted(j for j, _ in actions)
        t = int(rng.integers(len(stations) - 1))
        a, b = stations[t : t + 2]
        g = q[b] - P[a]
        x[b] = DELTA if seed % 4 == 1 else -DELTA
    plant = Fixture(g, x, seed, q)
    reads = {}
    bounds = []
    steps = []

    def measure(slot, items):
        ix = [keys.index(v) for v in items]
        f, r = plant.sense(slot, ix)
        bounds.extend(r.tolist())
        for k, i, value in zip(items, ix, f, strict=True):
            y = value + G0 if i == 0 else value - X0
            a, b = menu.box[k]
            reads[k] = float(np.clip(400 * y, a, b))
        steps.append(items)

    if extend:
        if policy["depth"]:
            first = policy["first"]
            measure(0, [first])
            mode, j = lookup(policy, reads[first])
            if mode == "read":
                measure(1, [j])
        selected = relaxed.winner(reads)
        if selected is None:
            raise ValueError("uncertified choice")
        pending = menu.need[selected].difference(reads)
        if pending:
            measure(len(steps), sorted(pending))
    elif plan is None:
        # Deliberately simple fallback. No claim that this query count is minimal.
        measure(0, sorted(set().union(*menu.need)))
    elif plan["depth"]:
        first = plan["first"]
        measure(0, [first])
        mode, j = lookup(plan, reads[first])
        if mode == "read":
            measure(1, [j])
    pick = menu.winner(reads)
    if extend:
        # The decision stays committed, the final read only fills in its force.
        if not menu.need[selected].issubset(reads):
            raise ValueError("missing force term")
        pick = selected
    if pick is None:
        raise ValueError("no executable decision")
    s, t = actions[pick]
    obs = {keys.index(k) - 1: value / 400 for k, value in reads.items() if k != keys[0]}
    result = plant.execute((s, t), reads[keys[0]] / 400, obs)
    actual = scores(g, x, q=q)
    best = min(actual[a, int(b)] for a, b in actions)
    return {
        "seed": seed,
        "fallback_available": fallback,
        "q": q.tolist(),
        "keys": keys,
        "actions": actions,
        "first": steps[0],
        **({"steps": steps, "deferred": extend and bool(pending)} if complete else {}),
        "queries": len(reads),
        "reads": reads,
        "g": g,
        "x": x.tolist(),
        "depth": plan["depth"] if plan else None,
        "score_only_depth": plain["depth"] if plain else None,
        "selected": [s, t],
        "best_N": best,
        "excess_N": actual[s, int(t)] - best,
        "bound_N": 2 * max(bounds),
        "physical": result,
    }


def summary(rows):
    out = {}
    for has, name in [(True, "both"), (False, "test_only")]:
        a = [v for v in rows if v["fallback_available"] == has]
        out[name] = {
            "n": len(a),
            "executable_in_two": sum(v["depth"] is not None for v in a),
            "score_in_two": sum(v["score_only_depth"] is not None for v in a),
            "queries": sum(v["queries"] for v in a),
            "passed": sum(v["physical"]["passed"] for v in a),
            "certified": sum(v["bound_N"] <= TOL for v in a),
            "exact": int(sum(v["excess_N"] < 1e-9 for v in a)),
            "max_excess_N": max(v["excess_N"] for v in a),
            "max_bound_N": max(v["bound_N"] for v in a),
        }
    return out


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(run, range(80000, 80024)))
    (dest / "heldout.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")
    (dest / "heldout_summary.json").write_text(
        json.dumps(summary(rows), indent=2) + "\n"
    )
