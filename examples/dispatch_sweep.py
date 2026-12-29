"""Retarget a single verified 64-cart physical model to 100 sets of goals."""
from __future__ import annotations

from collections import defaultdict
from functools import cache
import json
import platform
from statistics import mean, median
from time import perf_counter as clock

import mujoco as mj
import numpy as np

from kinetape import Edit, Tape
from kinetape.planning import optimize
from kinetape.verify import verify
from .mujoco_64 import (
    BUDGET, FAST, FRONTIER, FULL, GAP, MICRONS, N, SLOW, SPAN, TICKS,
    WARM, WEIGHT, WINDOW, check_line, local_mask, local_search,
)
from .mujoco_family import Meter
from .mujoco_fleet import Fleet, continuous, match, require, scenario

SEEDS = range(3000, 3100)
BASELINES = ("independent_flips", "best_of_three_local_searches")


def gap_only(t, i, state, action, ids, neighbors, new):
    if t < WARM or not i:
        return 0
    require(len(ids) and ids[0] == i - 1, "missing predecessor")
    gap = round(float(neighbors[0, 0] - state[0]) * MICRONS)
    return -WEIGHT * max(0, GAP - gap)


def native(mask, family):
    """Collect target-independent quantities from an uninterrupted rollout."""
    a = np.zeros((TICKS, N, 2))
    a[:, :, 0] = FAST
    for i in range(N):
        if mask & (1 << i):
            a[WARM:, i, 0] = SLOW
    states, _ = continuous(Fleet(), a, depth=N)
    match(f"native {mask:#x}", family.states(mask), states)
    x = states[:, :, 0]
    gaps = -np.diff(x[WARM:-1], axis=1)
    short = np.maximum(0, GAP - np.rint(gaps * MICRONS).astype(np.int64))
    penalties = [0, *(WEIGHT * short.sum(axis=0)).tolist()]
    require(sum(penalties) == -family.score(mask), "gap penalty mismatch")
    ends = np.rint(x[-1] * MICRONS).astype(np.int64).tolist()
    return list(zip(ends, penalties))


def native_cover(family):
    # Recheck both conditions needed for a three-bit local table.
    check_line(family.program)
    for i, rows in enumerate(family.program["frames"][-1]):
        allowed = ((1 << min(i + 1, SPAN)) - 1) << max(0, i + 1 - SPAN)
        require(all(c & ~allowed == 0 for c, _, _ in rows), "terminal scope too wide")
    tables = [{} for _ in range(N)]
    masks = []
    for pattern in range(1 << SPAN):
        mask = sum(((pattern >> (i % SPAN)) & 1) << i for i in range(N))
        masks.append(mask)
        for i, values in enumerate(native(mask, family)):
            key = local_mask(mask, i)
            require(tables[i].setdefault(key, values) == values, "inconsistent cover")
    for i, table in enumerate(tables):
        require(len(table) == 1 << min(i + 1, SPAN), "incomplete cover")
    return tables, masks


def independent_dp(tables, goals):
    """Optimize native local losses by carrying only the last two bits."""
    current = {0: (0, 0)}
    for i, table in enumerate(tables):
        following = {}
        for price, prefix in current.values():
            for choice in (0, 1):
                mask = prefix | (choice << i)
                end, gap_cost = table[local_mask(mask, i)]
                cost = gap_cost + WINDOW * abs(end - goals[i])
                pair = (mask >> max(0, i - 1)) & 3
                item = (price + cost, mask)
                following[pair] = min(item, following.get(pair, item))
        current = following
    return min(current.values())


def solve(seed, base, origins, tables, timing):
    start = clock()
    rng = np.random.Generator(np.random.PCG64(seed))
    advances = rng.integers(145_000, 390_001, size=N)
    goals = (origins + advances).tolist()
    # Each cart's final state rows form a disjoint partition. Exactly one
    # position contributes to its terminal penalty for any chosen mask.
    terms = base.terms.copy()
    for i, rows in enumerate(base.program["frames"][-1]):
        for care, on, state in rows:
            end = round(float(state[0]) * MICRONS)
            terms.append((care, on, -WINDOW * abs(end - goals[i])))
    prepared = clock()
    best, value, width = optimize(N, terms)
    optimized = clock()

    @cache
    def score(mask):
        return sum(v for care, on, v in terms if mask & care == on)

    require(score(best) == value, "inconsistent optimizer output")
    independent = sum(1 << i for i in range(N) if score(1 << i) > score(0))
    greedy_done = clock()
    starts = [0, FULL, independent]
    local = max([local_search(score, m) for m in starts], key=score)
    local_done = clock()

    dp_loss, dp_mask = independent_dp(tables, goals)
    require(dp_loss == -value == -score(dp_mask), "native chain optimum mismatch")
    plans = {}
    for label, mask in zip((*BASELINES, "optimum"), (independent, local, best)):
        loss = -score(mask)
        parts = [table[local_mask(mask, i)] for i, table in enumerate(tables)]
        direct = sum(p + WINDOW * abs(end - g) for (end, p), g in zip(parts, goals))
        require(loss == direct and loss > 0, "native table plan loss mismatch")
        plans[label] = {
            "mask_hex": f"0x{mask:016x}", "integer_loss": loss,
            "weighted_loss_m": loss / (WINDOW * MICRONS),
            "loss_reduction_to_optimum_pct": 100 * (loss + value) / loss,
        }
    timing["retarget"] += prepared - start
    timing["optimize"] += optimized - prepared
    timing["independent_and_objective_check"] += greedy_done - optimized
    timing["local_search_after_independent"] += local_done - greedy_done
    timing["check_chain_dp_and_plans"] += clock() - local_done
    return {
        "seed": seed, "advances_um": advances.tolist(), "width": width, "plans": plans,
        "native_dp_mask_hex": f"0x{dp_mask:016x}", "native_dp_integer_loss": dp_loss,
    }


def distribution(arr):
    return {"minimum": min(arr), "median": median(arr),
            "maximum": max(arr), "mean": mean(arr)}


def compare(records, name):
    baseline = [row["plans"][name] for row in records]
    optimum = [row["plans"]["optimum"] for row in records]
    differences = [b["integer_loss"] - o["integer_loss"]
                   for b, o in zip(baseline, optimum)]
    return {
        "joint_wins": sum(x > 0 for x in differences),
        "ties": sum(x == 0 for x in differences),
        "joint_losses": sum(x < 0 for x in differences),
        "reduction_pct": distribution([b["loss_reduction_to_optimum_pct"] for b in baseline]),
        "absolute_reduction_m": distribution([x / (MICRONS * WINDOW) for x in differences]),
    }


def main():
    model, initial, actions = scenario(lanes=1, depth=N, ticks=TICKS)
    meter = Meter(model)
    switches = [[Edit(t, i, np.array([SLOW, 0.])) for t in range(WARM, TICKS)]
                for i in range(N)]
    start = clock()
    tape = Tape(meter, initial, actions)
    origins = np.rint(tape.states[WARM, :, 0] * MICRONS).astype(np.int64)
    recorded = clock()
    base = tape.compile(switches, gap_only, frontier=FRONTIER, calls=BUDGET)
    compiled = clock()
    calls = meter.calls
    require(calls == base.stats["total_physics_calls"], "callback count mismatch")
    checked = verify(tape, switches, gap_only, base.program, max_calls=BUDGET)
    audited = clock()
    tables, cover = native_cover(base)
    reference = clock()

    before = meter.calls
    timings = defaultdict(float)
    rows = [solve(seed, base, origins, tables, timings) for seed in SEEDS]
    finished = clock()
    require(before == meter.calls, "unexpected physical steps during retargeting")
    spot_checks = []
    for row in (rows[0], rows[-1]):
        goals = (origins + row["advances_um"]).tolist()
        best = row["plans"]["optimum"]
        parts = native(int(best["mask_hex"], 16), base)
        actual = sum(p + WINDOW * abs(x - g) for (x, p), g in zip(parts, goals))
        require(actual == best["integer_loss"], "native optimum loss mismatch")
        spot_checks.append({"seed": row["seed"], "mask_hex": best["mask_hex"],
                            "integer_loss": actual})
    summary = {name: compare(rows, name) for name in BASELINES}
    print(json.dumps({
        "command": "python -m examples.dispatch_sweep",
        "python": platform.python_version(), "numpy": np.__version__, "mujoco": mj.__version__,
        "machine": platform.machine(), "platform": platform.system(),
        "physics_instances": 1, "profiles": len(rows),
        "generator": "NumPy PCG64, integer advances [145000,390000] um inclusive",
        "warmup_ticks": WARM, "decision_ticks": WINDOW, "carts": N,
        "speed_targets_mps": [FAST, SLOW], "soft_gap_um": GAP, "weight": WEIGHT,
        "compilation": base.stats,
        "retarget_and_solve_physics_calls": meter.calls - before,
        "projected_calls_avoided_vs_repeating_same_record_and_compile": (len(rows)-1) * calls,
        "local_verifier_calls": checked,
        "native_cover_masks_hex": [f"0x{mask:016x}" for mask in cover],
        "native_optimum_spot_checks": spot_checks,
        "native_verification_cart_steps": (len(cover) + len(spot_checks)) * TICKS * N,
        "native_dp_and_three_policy_scores_checked_per_profile": True,
        "seconds_one_run": {
            "record": recorded - start, "compile_gap_and_states": compiled - recorded,
            "verify": audited - compiled, "build_native_cover": reference - audited,
            "sweep_including_chain_checks": finished - reference,
            "sweep_breakdown": dict(timings),
            "native_spot_checks_and_summary": clock() - finished,
        },
        "weighted_loss_m": {name: distribution([r["plans"][name]["weighted_loss_m"]
                                                 for r in rows])
                            for name in (*BASELINES, "optimum")},
        "comparison": summary, "records": rows,
    }, indent=2))


if __name__ == "__main__":
    main()
