"""Offline checks. Write beside this file, even when launched outside the project."""

import json
import os
import sys
from itertools import combinations, product
from pathlib import Path

import numpy as np
from kinetape import probe

from context import cycle, lanes, observe, schedule


def windows(layout, order, ring):
    positions = np.arange(layout.size)[:, None]
    offsets = positions + np.arange(order)
    words = layout.ravel()[offsets % layout.size]
    if not ring:
        words[offsets // layout.shape[1] != positions // layout.shape[1]] = -1
    return words


def formula(words, rows, width):
    expanded = np.column_stack([rows, np.zeros(len(rows), dtype=bool)])
    loss = np.zeros((len(words) + 1, len(rows)), dtype=np.int32)
    for depth, labels in enumerate(words.T):
        start = depth * width
        loss[1:, start:] += expanded[start:, labels].T
    return len(words) // 2 - loss


def simulate(layout, rows, width, ring, follow=True):
    labels = np.arange(-1, layout.size)
    return np.vstack([observe(layout, rows, width, labels[start:start + 128], ring, follow)
                      for start in range(0, len(labels), 128)])


def histogram(table):
    result = np.zeros(table.shape[1] + 1, dtype=np.int64)
    witness, best = None, len(result)
    for index, row in enumerate(table[1:], 1):
        distances = np.count_nonzero(row != table[:index], axis=1)
        result += np.bincount(distances, minlength=len(result))
        if distances.min() < best:
            best = int(distances.min())
            witness = [int(distances.argmin()), index]
    assert result.sum() == len(table) * (len(table) - 1) // 2
    return best, witness, result.tolist()


def decode_check(table, distance, witness):
    substitutions = (distance - 1) // 2
    erasures = distance - 1 - 2 * substitutions
    for label, row in enumerate(table):
        reading = row.tolist()
        for offset in range(substitutions + erasures):
            pos = (label + offset) % len(row)
            reading[pos] = 0 if offset < substitutions else None
        assert probe.decode(table, reading, distance) == label
    first, second = table[witness]
    common = [int(left) if left == right else None for left, right in zip(first, second)]
    assert common.count(None) == distance and probe.decode(table, common, distance) is None
    return dict(correct=len(table), substitutions=substitutions, erasures=erasures,
                erased_witness_rejected=True)


def distinct(matrix):
    return len({row.tobytes() for row in matrix})


def controls(layout, rows, width, order, ring):
    types = rows.shape[1]
    periodic = (np.arange(layout.shape[1]) + np.arange(len(layout))[:, None]) % types
    symmetric = simulate(periodic, rows, width, ring)
    solo = simulate(layout, rows, width, ring, False)
    generator = np.random.default_rng(20261231)
    random_counts = []
    for trial in range(32):
        shuffled = generator.permutation(layout.ravel()).reshape(layout.shape)
        contexts = windows(shuffled, order, ring)
        counts = formula(contexts, rows, width)
        assert distinct(counts[1:]) == distinct(contexts)
        if trial == 0:
            assert np.array_equal(simulate(shuffled, rows, width, ring), counts)
        random_counts.append(distinct(contexts))
    assert distinct(solo[1:]) == types
    return dict(no_follow=distinct(solo[1:]), periodic=distinct(symmetric[1:]),
                random=random_counts, random_mean=float(np.mean(random_counts)),
                random_min=min(random_counts), random_max=max(random_counts))


def cut_bound(width):
    return 2 * width // 3 - int(width % 12 in (3, 8, 9))


def design_check():
    cuts = list(combinations(range(4), 2))
    valid = [block for block in product(range(6), repeat=4)
             if all(sum(label in cuts[cut] for cut in block) == 2 for label in range(4))]
    increments = {length: {tuple(sum(min(cut, 5 - cut) == axis for cut in block[:length])
                                 for axis in range(3)) for block in valid}
                  for length in range(1, 5)}
    totals = {(0, 0, 0)}
    for width in range(1, 65):
        partial = (width - 1) % 4 + 1
        possible = {tuple(map(sum, zip(left, right))) for left in totals
                    for right in increments[partial]}
        if partial == 4:
            totals = possible
        if width >= 3:
            expected = width - min(map(max, possible))
            blocks = schedule(4, 4, width).reshape(4, width, 4)
            assert (blocks.reshape(-1, 4, 4).sum(axis=1) == 2).all()
            assert (blocks.sum(axis=1) > 0).all()
            achieved = min(int(np.sum(block[:, left] != block[:, right]))
                           for block in blocks for left, right in cuts)
            assert achieved == expected == cut_bound(width)
    fail = simulate(cycle(4, 4)[None, :], schedule(4, 4, 2), 2, True)
    assert distinct(fail[1:]) < 256
    layout = cycle(4, 3)[None, :]
    fastest = schedule(4, 4, 3)[[0, 2, 1, 3] * 2]
    short = simulate(layout, fastest, 3, True)
    assert np.array_equal(short, formula(windows(layout, 3, True), fastest, 3))
    assert histogram(short)[0] == 1 and distinct(short) == 65
    return dict(legal_four_slot_blocks=len(valid), exact_first_block_widths=[3, 64],
                shortest_four_types_order_three=dict(widths=[3, 3, 2], slots=8,
                                                     matched=len(short), distance=1),
                width_two_distinct_of_256=distinct(fail[1:]))


def verify(types, order, width, ring):
    layout = cycle(types, order)[None, :] if ring else lanes(types, order)
    rows = schedule(types, order, width)
    assert (np.bincount(layout.ravel()) == layout.size // types).all()
    assert (rows.sum(axis=1) == types // 2).all()
    assert (rows.reshape(-1, 4, types).sum(axis=1) == 2).all()
    assert (rows.reshape(order, width, types).sum(axis=1) > 0).all()
    words = windows(layout, order, ring)
    assert distinct(words) == layout.size == types ** order + (0 if ring else types * (order - 1))
    predicted = formula(words, rows, width)
    counts = simulate(layout, rows, width, ring)
    assert np.array_equal(predicted, counts)
    distance, witness, hist = histogram(counts)
    expected = {2: width, 4: cut_bound(width), 8: 4}[types] if ring else width // 2
    assert distance == expected and hist[0] == 0
    result = dict(types=types, order=order, width=width, slots=len(rows),
                  topology='ring' if ring else 'open', robots=layout.size,
                  matched=len(counts), pairs=sum(hist), distance=distance,
                  histogram=hist, witness_rows=witness, decoding=decode_check(counts, distance, witness),
                  controls=controls(layout, rows, width, order, ring))
    print(types, order, width, result['topology'], layout.size, distance,
          result['controls']['random_mean'], flush=True)
    return result


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    root = Path(os.environ['KINETAPE_ROOT']).resolve()
    assert Path(probe.__file__).resolve() == root / 'kinetape/probe.py'
    cases = [(4, 4, 3, True), (2, 10, 2, True), (4, 6, 6, True), (4, 5, 8, False),
             (4, 4, 14, True), (8, 3, 8, True)]
    report = dict(python=sys.version.split()[0], numpy=np.__version__, seed=20261231,
                  design_check=design_check(), cases=[verify(*case) for case in cases])
    Path(__file__).with_name('result.json').write_text(json.dumps(report, indent=2) + '\n')
