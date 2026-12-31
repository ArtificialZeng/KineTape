import json
import os
from collections import Counter
from itertools import combinations
from pathlib import Path

import numpy as np

from core import UNIT, adaptive, library
from fixed import earliest_fixed
from lower import seven_bound


def require(condition):
    if not condition:
        raise ValueError('certificate failed')


def load():
    root = Path(os.environ['KINETAPE_ROOT']) / 'results'
    book = json.loads((root / 'shared_book.json').read_text())
    require(book['hypotheses'] == [[]] + [[cart] for cart in range(64)])
    with np.load(root / 'shared_speeds.npz', allow_pickle=False) as data:
        require(np.array_equal(book['schedule'], data['schedule']))
        raw = data['following']
    require(raw.shape == (8, 9, 24, 4, 8) and raw.dtype == np.float64)
    require(np.all((raw >= .25) & (raw < 1)))
    speeds = (raw * UNIT).astype(np.int64)
    require(np.array_equal(speeds / UNIT, raw))
    rows = np.zeros((65, 8), dtype=int)
    for cart in range(64):
        rows[cart + 1, cart // 8] = cart % 8 + 1
    worlds = speeds[np.arange(8), rows].transpose(0, 2, 3, 1, 4).reshape(65, 24, 4, 64)
    sampled = worlds[:, np.arange(24), np.array(book['sample_ticks']) - 1]
    require(np.array_equal((sampled / UNIT > np.array(book['thresholds'])[:, None]).sum(-1),
                           book['counts']))
    return speeds, worlds


def observe(world, query):
    width, slot, tick, numerator, cutoff = query
    return int(np.count_nonzero(2 * world[slot - 1, tick - 1] > numerator) > cutoff)


def diagnose(tree, ask):
    while isinstance(tree, list):
        query, zero, one = tree
        tree = one if ask(query) else zero
    return tree


def replay(tree, worlds):
    lengths, ends, widths = [], [], []
    for label, world in enumerate(worlds):
        log = []

        def ask(query):
            require(not log or query[1] > log[-1][1])
            log.append(query)
            return observe(world, query)

        require(diagnose(tree, ask) == label)
        lengths.append(len(log))
        ends.append(log[-1][1])
        widths.extend(query[0] for query in log)
    require(max(lengths) == 7)
    return dict(tree=tree, depth_histogram=dict(sorted(Counter(lengths).items())),
                bit_sum=sum(lengths), last_slot=max(ends), width=min(widths))


def frontier(options, worlds):
    output = {}
    for end in range(11, 25):
        pool = [(mask, query) for mask, query in options if query[1] <= end]
        widths = sorted({query[0] for mask, query in pool})

        def attempt(width):
            return adaptive([(mask, query) for mask, query in pool if query[0] >= width], 7)

        low, high = 0, len(widths)
        while high - low > 1:
            middle = (low + high) // 2
            if attempt(widths[middle]) is None:
                high = middle
            else:
                low = middle
        width = widths[low]
        require(attempt(width + 1) is None)
        record = replay(attempt(width), worlds)
        require(record['width'] == width and record['last_slot'] <= end)
        output[end] = record
    return output


def main():
    speeds, worlds = load()
    options = list(library(speeds))
    for mask, query in options:
        width, slot, tick, numerator, cutoff = query
        delta = 2 * worlds[:, slot - 1, tick - 1] - numerator
        require(int(abs(delta).min()) == width and 50 * width >= UNIT)
        require(np.count_nonzero(delta[0] > 0) == 32)
        require(mask == sum(observe(world, query) << row for row, world in enumerate(worlds)))

    def ties(pool):
        return [(left, right) for left, right in combinations(range(65), 2)
                if not any(((mask >> left) ^ (mask >> right)) & 1 for mask, query in pool)]

    early = ties([(mask, query) for mask, query in options if query[1] <= 10])
    trees = frontier(options, worlds)
    ceiling = ties([(mask, query) for mask, query in options if query[0] > trees[24]['width']])
    require(early and ceiling and trees[24]['bit_sum'] == 392)
    impossible, states = earliest_fixed(options, 13)
    first, _ = earliest_fixed(options, 14)
    require(impossible is None and first)
    nine = [options[index][1] for index in (17, 31, 36, 56, 60, 148, 157, 177, 202)]
    for schedule in (first, nine):
        require(all(prev[1] < curr[1] for prev, curr in zip(schedule, schedule[1:])))
        require(len({tuple(observe(world, query) for query in schedule) for world in worlds}) == 65)
    result = dict(labels='0 healthy; row i=1..64 means cap on cart i-1',
                  query='[clearance numerator, slot, tick, speed numerator, count cutoff]',
                  denominator=2 * UNIT, node='[query, if_zero, if_one] or row number',
                  slot_splits=len(options), unique_splits=len(set(mask for mask, query in options)),
                  ties_through_10=early, ties_above_max_clearance=ceiling, adaptive=trees,
                  fixed=dict(min_bits_interval=[8, 9], no_seven_calls_by_remaining=seven_bound(options),
                             deadline13_states=states, earliest=first, nine=nine))
    Path(__file__).with_name('result.json').write_text(json.dumps(result, separators=(',', ':')) + '\n')
    print(len(options), result['unique_splits'], early, ceiling, states, len(first),
          result['fixed']['no_seven_calls_by_remaining'])
    for end, record in trees.items():
        print(end, record['last_slot'], record['width'], record['width'] / (2 * UNIT), record['bit_sum'])


if __name__ == '__main__':
    main()
