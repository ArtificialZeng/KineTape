"""Check every compiled brake combination against continuous MuJoCo rollout.

Run from the checkout with python -m examples.mujoco_family.
"""
from fractions import Fraction
from itertools import permutations
from math import factorial
import json
import time

import mujoco as mj
import numpy as np

from kinetape import Tape
from .mujoco_fleet import Fleet, brake_edits, continuous, match, require, scenario

# Two interacting brake commands per lane, with two independent lanes.
LANES, DEPTH, TICKS = 2, 4, 70
# lane, rank within lane, first control tick, number of braking ticks
PULSES = ((0, 0, 10, 20), (0, 1, 21, 12), (1, 0, 11, 22), (1, 2, 27, 11))
COUNT = 1 << len(PULSES)


class Meter:
    """Count actual step callbacks without reading KineTape statistics."""

    def __init__(self, model):
        self.model = model
        self.radius = model.radius
        self.calls = 0

    def step(self, *args):
        self.calls += 1
        return self.model.step(*args)


def progress(t, i, state, action, ids, neighbors, new_state):
    """Integer micrometers. Endpoint rounding makes the sum telescope exactly."""
    return round(float(new_state[0]) * 1e6) - round(float(state[0]) * 1e6)


def independent_rollouts():
    """No Tape, Edit, reward callback or state restore in this reference path."""
    model = Fleet()
    for mask in range(COUNT):
        actions = np.zeros((TICKS, LANES * DEPTH, 2))
        actions[:, :, 0] = 0.80
        actions[:, DEPTH:, 1] = 1.45
        for bit, (lane, rank, first, duration) in enumerate(PULSES):
            if mask & (1 << bit):
                actions[first:first+duration, lane*DEPTH+rank, 0] = 0
        states, _ = continuous(model, actions, depth=DEPTH)
        # Recompute total fleet progress from just two frames, without the callback.
        x = np.rint(states[[0, -1], :, 0] * 1e6).astype(np.int64)
        yield mask, states, int(x[1].sum() - x[0].sum())


def known_lane_tree(model, initial, actions):
    """A hand partition plus prefix tree, possible because the lanes stay apart.

    This comparator uses Tape's full recorder only, with no compiler or fork.
    Neither the controller nor the physics callback reads absolute IDs or ticks.
    """
    tree, steps = {}, 0
    for lane in range(LANES):
        cars = slice(lane * DEPTH, (lane + 1) * DEPTH)
        for pair in range(4):
            commands = actions[:, cars].copy()
            start, parent = 0, None
            if pair:
                # The highest enabled bit is the last chronological intervention.
                for bit in range(2):
                    if pair & (1 << bit):
                        _, rank, start, duration = PULSES[2 * lane + bit]
                        commands[start:start+duration, rank, 0] = 0
                        parent = tree[lane, pair ^ (1 << bit)]
            origin = initial[cars] if parent is None else parent[start]
            suffix = Tape(model, origin, commands[start:]).states
            steps += (TICKS - start) * DEPTH
            tree[lane, pair] = (suffix if parent is None else
                                np.concatenate((parent[:start], suffix)))
    require(model.calls == steps, "unexpected count in manual tree")
    return tree, steps


def exhaustive_shapley(values):
    """Average marginal progress over all 24 orders of the brake switches."""
    k = len(PULSES)
    totals = [0] * k
    for order in permutations(range(k)):
        before = 0
        for bit in order:
            after = before | (1 << bit)
            totals[bit] += values[after] - values[before]
            before = after
    return [Fraction(total, factorial(k)) for total in totals]


def interactions(values):
    # A value of zero means the two interventions add without interaction.
    pairs = [values[0] + values[a | b] - values[a] - values[b]
             for a, b in ((1, 2), (4, 8))]
    require(all(pairs), "expected non-additive brakes within each lane")
    for mask in range(COUNT):
        require(values[mask] + values[0] == values[mask & 3] + values[mask & 12],
                "unexpected cross-lane interaction")
    return pairs


def main():
    model, initial, actions = scenario(lanes=LANES, depth=DEPTH, ticks=TICKS)
    meter, baseline = Meter(model), Meter(Fleet())
    switches = [brake_edits(*pulse, depth=DEPTH) for pulse in PULSES]
    start = time.perf_counter()
    tape = Tape(meter, initial, actions)
    base_calls = meter.calls
    require(base_calls == TICKS * LANES * DEPTH, "unexpected record count")
    recorded = time.perf_counter()
    family = tape.compile(switches, progress)
    compiled = time.perf_counter()

    compiled_calls = meter.calls
    tree, steps = known_lane_tree(baseline, initial, actions)
    factored = time.perf_counter()
    expected = []
    for mask, native_states, native_progress in independent_rollouts():
        manual = np.concatenate((tree[0, mask & 3], tree[1, mask >> 2]), axis=1)
        match(f"hand tree {mask} vs continuous", manual, native_states)
        match(f"mask {mask} vs continuous", family.states(mask), native_states)
        require(family.score(mask) == native_progress, f"progress mismatch at {mask}")
        expected.append(native_progress)
    pairs = interactions(expected)
    exact = exhaustive_shapley(expected)
    require(list(family.shapley()) == exact, "Shapley values differ from permutations")
    require(sum(exact) == expected[-1] - expected[0], "marginals do not sum to change")
    best, score, width = family.optimize()
    require(expected[best] == score == max(expected), "optimization mismatch")
    require(family.stats["total_physics_calls"] == compiled_calls, "step count mismatch")
    require(meter.calls == compiled_calls, "physics called during result queries")

    print(json.dumps({
        "mujoco": mj.__version__, "numpy": np.__version__,
        "lanes": LANES, "cars_per_lane": DEPTH, "ticks": TICKS,
        "pulses_lane_rank_start_duration": PULSES,
        "checked_masks": COUNT,
        "packed_snapshots_checked": COUNT * (TICKS + 1) * DEPTH * LANES,
        "all_masks_byte_equal_to_continuous": True,
        "all_hand_tree_masks_byte_equal_to_continuous": True,
        "all_scores_equal_to_endpoint_difference": True,
        "all_shapley_equal_to_permutations": True,
        "progress_um_by_mask": expected,
        "shapley_um": [str(v) for v in exact],
        "within_lane_pair_interaction_um": pairs,
        "best_mask": best,
        "best_score_um": score,
        "peak_elimination_width": width,
        "cross_lane_additive": True,
        "full_cart_steps_all_masks": COUNT * LANES * DEPTH * TICKS,
        "cart_steps_if_split_into_lanes": 4 * LANES * DEPTH * TICKS,
        "known_lane_prefix_tree_cart_steps": steps,
        "record_cart_steps": base_calls,
        "record_plus_compilation_cart_steps": compiled_calls,
        "query_cart_steps": meter.calls - compiled_calls,
        "compilation": family.stats,
        "single_run_seconds": {
            "record": recorded - start, "compile": compiled - recorded,
            "known_lane_prefix_tree_record": factored - compiled,
        },
    }, indent=2))


if __name__ == "__main__":
    main()
