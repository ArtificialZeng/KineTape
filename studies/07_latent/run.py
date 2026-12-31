"""Offline exact checks. Run without -O; see REPORT.md for the command."""
import json
import os
from collections import Counter, defaultdict
from itertools import product
from math import comb
from pathlib import Path

import kinetape
from latent import encode, plan, recover, step


def tick(mask, green):
    movers = mask & ~(mask << 1) & ~1
    gate_exit = mask & green
    return (mask ^ movers ^ gate_exit) | (movers >> 1), gate_exit


def raw_word(masks, word):
    readings = []
    for green in word:
        masks, exits = zip(*(tick(mask, green) for mask in masks))
        readings.append(sum(exits))
    return tuple(readings)


def fib(index):
    low, high = 0, 1
    for _ in range(index):
        low, high = high, low + high
    return low


def check_structure():
    checks, census = 0, []
    for length in range(1, 17):
        signatures = set()
        for mask in range(1 << length):
            row = encode(mask)
            signatures.add(row)
            for green in (0, 1):
                after, count = tick(mask, green)
                assert step((row,), green) == ((encode(after),), count)
                checks += 1
        counts = Counter(row[-1] for row in signatures if row)
        assert counts == {time: fib(min(time, 2 * length - time))
                          for time in range(1, 2 * length)}
        assert len(signatures) == fib(length + 3) - 1
        census.append(len(signatures))
    rows = []
    for length, lanes in [(5, 3), (8, 4), (12, 8), (20, 8)]:
        types = fib(length + 3) - 1
        rows.append(dict(length=length, lanes=lanes, labeled=1 << (length * lanes),
                         unlabeled=comb((1 << length) + lanes - 1, lanes),
                         quotient=comb(types + lanes - 1, lanes), lane_types=types))
    return dict(transitions=checks, lane_types_by_length=census, cardinalities=rows)


def columns(masks, length):
    return tuple(sum(1 << lane for lane, mask in enumerate(masks) if mask >> cell & 1)
                 for cell in range(length))


def parallel_tick(cells, green):
    ahead = (0 if green else -1,) + cells[:-1]
    behind = cells[1:] + (0,)
    after = tuple((here & front) | (back & ~here)
                  for front, here, back in zip(ahead, cells, behind))
    return after, cells[0].bit_count() if green else 0


def tomography(length, exhaust=False):
    masks = [mask for mask in range(1 << length) for _ in range(1 + mask % 3)]
    start = columns(masks, length)
    probes = set(map(encode, range(1 << length))) - {()}
    readings = {}
    for probe in probes:
        cells = start
        for time in range(1, probe[-1] + 1):
            cells, reading = parallel_tick(cells, int(time in probe))
        readings[probe] = reading
    decoded = recover(len(masks), readings)
    assert decoded == Counter(map(encode, masks))
    report = dict(length=length, lanes=len(masks), scalar_probes=len(probes),
                  reset_ticks=sum(row[-1] for row in probes), exact_histogram=True)
    if exhaust:
        stack = [(start, tuple(sorted(decoded.elements())), 0)]
        checked = 0
        while stack:
            cells, fleet, depth = stack.pop()
            for green in (0, 1):
                updated, actual = parallel_tick(cells, green)
                predicted, expected = step(fleet, green)
                assert actual == expected
                checked += 1
                if depth + 1 < 2 * length - 1:
                    stack.append((updated, predicted, depth + 1))
        assert checked == (1 << (2 * length)) - 2
        report.update(all_nonempty_words=checked, nonprobe_words=checked - len(probes))
    return report


PAY = (0, 1, -1, -3)
HORIZON = 7
WITNESS = ((0, 15, 28), (1, 28, 28))


def evaluate(masks, policy):
    score, word, trace = 0, '', ''
    while policy:
        green, children = policy
        masks, exits = zip(*(tick(mask, green) for mask in masks))
        count = sum(exits)
        word += str(green)
        trace += str(count)
        score += PAY[count]
        policy = children[count] if count in children else children[None]
    assert len(word) == HORIZON
    return score, word, trace


def history_optimum(leaves):
    for _ in range(HORIZON):
        actions = defaultdict(lambda: [0, 0])
        for (side, word, trace), value in leaves.items():
            actions[side, word[:-1], trace[:-1]][word[-1]] += value
        leaves = {history: max(values) for history, values in actions.items()}
    return sum(leaves.values())


def planning():
    starts = list(product(range(32), repeat=3))
    worlds, representative = Counter(), {}
    for masks in starts:
        fleet = tuple(sorted(map(encode, masks)))
        worlds[fleet] += 1
        representative[fleet] = masks
    groups = defaultdict(Counter)
    for fleet, weight in worlds.items():
        passive = raw_word(representative[fleet], [1] * 9)
        groups[passive][fleet] = weight
    assert len(worlds) == 1540 and len(groups) == 945
    prior = tuple(sorted(worlds.items()))
    blind, blind_policy = plan(prior, HORIZON, False)
    online, online_policy = plan(prior, HORIZON)
    policies, fixed, adaptive, strict, mass = {}, 0, 0, 0, 0
    for passive, weights in groups.items():
        belief = tuple(sorted(weights.items()))
        base, schedule = plan(belief, HORIZON, False)
        value, policy = plan(belief, HORIZON)
        assert value >= base
        fixed += base
        adaptive += value
        if value > base:
            strict += 1
            mass += sum(weights.values())
        policies[passive] = schedule, policy
    best_group = {key: -10**9 for key in groups}
    best_world = Counter()
    best_blind = 0
    with_side, no_side = Counter(), Counter()
    for word in product((0, 1), repeat=HORIZON):
        exits = [raw_word((mask,), word) for mask in range(32)]
        totals = Counter()
        for passive, weights in groups.items():
            for fleet, weight in weights.items():
                traces = [exits[mask] for mask in representative[fleet]]
                trace = tuple(map(sum, zip(*traces)))
                score = sum(PAY[num] for num in trace)
                with_side[passive, word, trace] += weight * score
                no_side[None, word, trace] += weight * score
                totals[passive] += weight * score
                best_world[fleet] = max(best_world[fleet], score)
            best_group[passive] = max(best_group[passive], totals[passive])
        best_blind = max(best_blind, sum(totals.values()))
    revealed = sum(weight * best_world[fleet] for fleet, weight in worlds.items())
    assert blind == best_blind and fixed == sum(best_group.values())
    assert online == history_optimum(no_side) and adaptive == history_optimum(with_side)
    assert revealed == sum(weight * plan(((fleet, 1),), HORIZON)[0]
                           for fleet, weight in worlds.items())
    replay = [0] * 4
    for masks in starts:
        passive = raw_word(masks, [1] * 9)
        for index, policy in enumerate((blind_policy, online_policy, *policies[passive])):
            replay[index] += evaluate(masks, policy)[0]
    assert replay == [blind, online, fixed, adaptive]
    passive = raw_word(WITNESS[0], [1] * 9)
    assert passive == raw_word(WITNESS[1], [1] * 9)
    witness = []
    for masks in WITNESS:
        fleet = tuple(sorted(map(encode, masks)))
        witness.append(dict(masks=masks, multiplicity=worlds[fleet],
                            fixed=evaluate(masks, policies[passive][0]),
                            feedback=evaluate(masks, policies[passive][1])))
    assert sum(item['multiplicity'] for item in witness) == sum(groups[passive].values())
    assert strict > 0 and online > blind and revealed >= adaptive > fixed
    return dict(starts=len(starts), horizon=HORIZON, quotient=len(worlds),
                passive_classes=len(groups), ambiguous=sum(len(group) > 1 for group in groups.values()),
                strict_classes=strict, strict_starts=mass, open_loop_words=2**HORIZON,
                no_info_fixed=blind, no_info_feedback=online, passive_fixed=fixed,
                passive_feedback=adaptive, revealed=revealed,
                all_green=sum(sum(PAY[num] for num in key[:HORIZON]) * sum(group.values())
                              for key, group in groups.items()),
                witness_passive=passive, witness=witness)


class Cart:
    radius = 1.0

    def step(self, time, index, state, action, ids, neighbors):
        cell, lane = state
        if cell == 1:
            return cell - action[0], lane
        blocked = cell > 1 and any(other[0] == cell - 1 for other in neighbors)
        return cell - int(not blocked), lane


def tape_audit():
    root = Path(os.environ['KINETAPE_ROOT']).resolve()
    assert Path(kinetape.__file__).resolve().parent == root / 'kinetape'
    checked = 0
    for masks in WITNESS:
        initial = [(cell + 1, 2 * lane) for lane, mask in enumerate(masks)
                   for cell in range(5) if mask >> cell & 1]
        tape = kinetape.Tape(Cart(), initial, [[[0]] * len(initial)] * HORIZON)
        for word in product((0, 1), repeat=HORIZON):
            edits = [kinetape.Edit(time, index, [1]) for time, green in enumerate(word)
                     if green for index in range(len(initial))]
            frames = tape.fork(edits).states
            assert frames.tobytes() == tape.rerun(edits).states.tobytes()
            trace = tuple(int((frame[:, 0] == 0).sum()) for frame in frames[1:])
            assert trace == raw_word(masks, word)
            checked += 1
    return checked


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions required')
    results = dict(structure=check_structure(), tomography=[tomography(8, True), tomography(12)],
                   planning=planning(), tape_fork_and_rerun=tape_audit())
    Path(__file__).with_name('result.json').write_text(json.dumps(results, indent=2) + '\n')
    print(json.dumps(results['planning'], indent=2))
