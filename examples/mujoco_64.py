"""64 binary speed decisions in a connected line of MuJoCo carts.

Run from the repository root with python -m examples.mujoco_64.
"""
from __future__ import annotations

from collections import defaultdict
from fractions import Fraction
from itertools import permutations
from math import factorial
import json
import platform
import time

import mujoco as mj
import numpy as np

from kinetape import Edit, Tape
from kinetape.verify import verify
from .mujoco_fleet import Fleet, SUBSTEPS, continuous, match, require, scenario

N, WARM, WINDOW = 64, 18, 12
TICKS = WARM + WINDOW
FULL = (1 << N) - 1
SPAN = 3
SEED, MICRONS = 2028, 1_000_000
GAP, WEIGHT = 600_000, 3
FAST, SLOW = 0.8, 0.3
FRONTIER, BUDGET = 128, 60_000


def objective(goals):
    def reward(t, i, state, action, ids, neighbors, new):
        if t < WARM:
            return 0
        # The adjacent predecessor is always in range. We check this on the
        # complete conditional state tables, including at the terminal frame.
        cost = 0
        if i:
            require(len(ids) and ids[0] == i - 1, "unexpected predecessor")
            gap = round(float(neighbors[0, 0] - state[0]) * MICRONS)
            cost = WEIGHT * max(0, GAP - gap)
        if t == TICKS - 1:
            cost += WINDOW * abs(round(float(new[0]) * MICRONS) - goals[i])
        return -cost
    return reward


def check_line(program):
    """Bound every adjacent pair over all choices, even incompatible ones."""
    minimum, maximum = float("inf"), 0.
    for frame in program["frames"]:
        # Merge all choices into one axis-aligned box per cart.
        xy = [np.array([row[2][:2] for row in rows]) for rows in frame]
        lo = np.array([p.min(axis=0) for p in xy])
        hi = np.array([p.max(axis=0) for p in xy])
        minimum = min(minimum, float((lo[:-1, 0] - hi[1:, 0]).min()))
        dx = hi[:-1, 0] - lo[1:, 0]
        dy = np.maximum(hi[:-1, 1] - lo[1:, 1], hi[1:, 1] - lo[:-1, 1])
        maximum = max(maximum, float(np.hypot(dx, dy).max()))
    require(minimum > 0.30 and maximum < Fleet.radius, "connected line bound failed")
    for frame in program["rewards"]:
        for i, rows in enumerate(frame):
            allowed = ((1 << min(i + 1, SPAN)) - 1) << max(0, i + 1 - SPAN)
            require(all(care & ~allowed == 0 for care, _, _ in rows),
                    "reward scope exceeds the three-cart window")
    return minimum, maximum


def direct(mask, goals, family):
    """Persistent native simulation, no tape or reward callback in scoring."""
    actions = np.zeros((TICKS, N, 2))
    actions[:, :, 0] = FAST
    for i in range(N):
        if mask & (1 << i):
            actions[WARM:, i, 0] = SLOW
    states, _ = continuous(Fleet(), actions, depth=N)
    match(f"native {mask:#x}", family.states(mask), states)
    x = states[:, :, 0]
    error = np.abs(np.rint(x[-1] * MICRONS).astype(np.int64) - goals)
    gaps = -np.diff(x[WARM:-1], axis=1)
    short = np.maximum(0, GAP - np.rint(gaps * MICRONS).astype(np.int64))
    loss = WINDOW * error
    loss[1:] += WEIGHT * short.sum(axis=0)
    require(-int(loss.sum()) == family.score(mask), "native loss mismatch")
    return loss, int(error.sum()), int(short.sum())


def local_mask(mask, i):
    return (mask >> max(0, i + 1 - SPAN)) & ((1 << min(i + 1, SPAN)) - 1)


def independently_solve(family, native):
    """Recover costs from 8 continuous rollouts and solve via a chain DP."""
    costs = [{} for _ in range(N)]
    for pattern in range(1 << SPAN):
        # Every length-three window sees all eight assignments across the runs.
        mask = sum(((pattern >> (i % SPAN)) & 1) << i for i in range(N))
        losses = native(mask)[0]
        for i, loss in enumerate(losses):
            key = local_mask(mask, i)
            require(costs[i].setdefault(key, int(loss)) == loss, "unstable local cost")

    # Compare each local table with the sum of all certified rewards in that column.
    dp = {0: (0, 0)}
    credit = [Fraction(0) for _ in range(N)]
    effects = defaultdict(int)
    for i, table in enumerate(costs):
        width = min(i + 1, SPAN)
        offset = i + 1 - width
        require(len(table) == 1 << width, "missing assignment")
        for key, loss in table.items():
            mask = key << offset
            total = sum(value for frame in family.program["rewards"]
                        for care, on, value in frame[i] if mask & care == on)
            require(-total == loss, "native conditional cost mismatch")
            # Sum overlapping finite differences in the global bit coordinates.
            for sub, value in table.items():
                if sub & key == sub:
                    effects[mask] += (-1) ** (key ^ sub).bit_count() * value

        # A new cart only reads the last two prior choices. Keep the cheapest
        # prefix per suffix. All other costs are finalized as we move rearward.
        following = {}
        for old_loss, old_mask in dp.values():
            for bit in (0, 1):
                mask = old_mask | (bit << i)
                candidate = (old_loss + table[local_mask(mask, i)], mask)
                suffix = mask & (((1 << (SPAN - 1)) - 1) << max(0, i + 2 - SPAN))
                following[suffix] = min(candidate, following.get(suffix, candidate))
        dp = following

        # Marginals of negative loss in every local ordering. The other carts
        # outside this term are dummy players, and credit is additive.
        for order in permutations(range(width)):
            before = 0
            for j in order:
                after = before | (1 << j)
                credit[offset + j] += Fraction(table[before] - table[after], factorial(width))
                before = after
    require(list(family.shapley()) == credit, "independent attribution failed")
    require(sum(credit) == family.score(FULL) - family.score(0), "credit sum failed")
    return min(dp.values()), credit, effects


def local_search(score, mask):
    """Take the best strictly improving one-bit flip until none exists."""
    while True:
        value, nxt = max((score(mask ^ (1 << i)), mask ^ (1 << i)) for i in range(N))
        if value <= score(mask):
            return mask
        mask = nxt


def main():
    model, initial, actions = scenario(lanes=1, depth=N, ticks=TICKS)
    switches = [[Edit(t, i, np.array([SLOW, 0.])) for t in range(WARM, TICKS)]
                for i in range(N)]
    start = time.perf_counter()
    tape = Tape(model, initial, actions)
    rng = np.random.Generator(np.random.PCG64(SEED))
    advances = rng.integers(145_000, 390_001, size=N)
    goals = (np.rint(tape.states[WARM, :, 0] * MICRONS).astype(np.int64) + advances).tolist()
    reward = objective(goals)
    recorded = time.perf_counter()
    family = tape.compile(switches, reward, frontier=FRONTIER, calls=BUDGET)
    compiled = time.perf_counter()
    best, score, width = family.optimize()
    optimized = time.perf_counter()
    verified = verify(tape, switches, reward, family.program, max_calls=BUDGET)
    minimum, maximum = check_line(family.program)
    audited = time.perf_counter()

    runs = {}

    def native(mask):
        if mask not in runs:
            runs[mask] = direct(mask, goals, family)
        return runs[mask]

    (dp_loss, dp_mask), credit, effects = independently_solve(family, native)
    pairs = [effects[3 << i] for i in range(N - 1)]
    triples = [effects[7 << i] for i in range(N - 2)]
    require(score == -dp_loss == family.score(dp_mask) == family.score(best),
            "independent chain solver failed")
    require(any(pairs) and any(triples), "no interaction between interventions")
    greedy = sum(1 << i for i in range(N) if family.score(1 << i) > family.score(0))
    single = local_search(family.score, 0)
    multi = max([single, local_search(family.score, FULL),
                 local_search(family.score, greedy)], key=family.score)
    plans = {"all_fast": 0, "all_slow": FULL, "independent_flips": greedy,
             "one_flip_from_fast": single, "best_of_three_local_searches": multi,
             "optimum": best}
    rows = {}
    for label, mask in plans.items():
        loss, error, short = native(mask)
        cost = int(loss.sum())
        rows[label] = {
            "mask_hex": f"0x{mask:016x}",
            "slow_carts": mask.bit_count(),
            "bits_different_from_optimum": (best ^ mask).bit_count(),
            "integer_loss": cost,
            "end_error_sum_m": error / MICRONS,
            "mean_headway_shortfall_sum_m": short / (WINDOW * MICRONS),
            "weighted_loss_m": cost / (WINDOW * MICRONS),
            "loss_reduction_to_optimum_pct": 100 * (cost - dp_loss) / cost,
        }

    print(json.dumps({
        "command": "python -m examples.mujoco_64",
        "python": platform.python_version(), "platform": platform.system(),
        "machine": platform.machine(), "numpy": np.__version__, "mujoco": mj.__version__,
        "carts": N, "switches": N,
        "assignment_count_decimal": str(1 << N),
        "seed_pcg64": SEED, "target_advances_um": advances.tolist(),
        "warmup_ticks": WARM, "choice_ticks": WINDOW,
        "dt_seconds": model.m.opt.timestep * SUBSTEPS,
        "substeps": SUBSTEPS, "target_speeds_mps": [FAST, SLOW],
        "soft_gap_um": GAP, "weight": WEIGHT,
        "frontier_cap": FRONTIER, "compile_and_verify_caps_each": BUDGET,
        "compilation": family.stats, "optimization_width": width,
        "local_verifier_calls": verified,
        "adjacent_min_x_separation_lower_bound_m": minimum,
        "adjacent_max_range_upper_bound_m": maximum,
        "nonadditive_adjacent_pairs": sum(bool(x) for x in pairs),
        "pair_second_difference_integer_loss_range": [min(pairs), max(pairs)],
        "nonadditive_adjacent_triples": sum(bool(x) for x in triples),
        "triple_third_difference_integer_loss_range": [min(triples), max(triples)],
        "independent_dp_best_mask_hex": f"0x{dp_mask:016x}",
        "independent_dp_loss": dp_loss,
        "independent_local_tables_and_shapley_checks": True,
        "shapley_score_fractions": [str(q) for q in credit],
        "native_rollout_masks_checked_hex": [f"0x{mask:016x}" for mask in runs],
        "native_snapshots_checked": len(runs) * (TICKS + 1) * N,
        "native_byte_and_score_checks": True,
        "plans": rows,
        "single_run_seconds": {"record_and_targets": recorded - start,
                               "compile": compiled - recorded, "optimize": optimized - compiled,
                               "verify_and_bounds": audited - optimized,
                               "native_and_policy_checks": time.perf_counter() - audited},
    }, indent=2))


if __name__ == "__main__":
    main()
