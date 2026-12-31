import os
from pathlib import Path

import numpy as np

from decoder import decode, freeze
from run import grid_pair, single_edits


def literal(book, sample):
    words, labels, _, bounds, _ = book
    variants = np.tile(sample, (24 * 65, 1))
    rows = np.arange(len(variants))
    variants[rows, rows // 65] = rows % 65
    distances = (variants[:, None] != words).sum(2)
    by_class = np.stack([distances[:, labels == label].min(1) for label in range(65)], axis=1)
    ordered = np.sort(by_class, axis=1)
    valid = (ordered[:, 0] <= max(bounds)) & (ordered[:, 1] >= ordered[:, 0] + 3)
    possible = np.unique(by_class[valid].argmin(1))
    assert len(possible) <= 1
    return int(possible[0]) if len(possible) else -1


def check():
    with np.load(Path(os.environ['KINETAPE_ROOT']) / 'results/shared_transfer.npz') as data:
        book = freeze(data['grid'], data['grid_counts'])
    words, labels, _, _, symbols = book
    pair = grid_pair(book)
    assert decode(book, np.array([pair['attacked']]))[0, 2] == pair['labels'][1]
    duplicate = np.repeat(words, 2, axis=0)
    doubled = (duplicate, labels.repeat(2), book[2].repeat(2), book[3], symbols)
    assert np.array_equal(decode(doubled, words)[:, 2], labels)
    rng = np.random.default_rng(111)
    queries = [np.zeros(24, dtype=int)]
    for changes in range(7):
        for sample in words[rng.choice(len(words), 3)]:
            edited = sample.copy()
            slots = rng.choice(24, changes, replace=False)
            edited[slots] = (edited[slots] + 1) % 65
            queries.append(edited)
    guesses = decode(book, np.array(queries))
    assert np.array_equal(guesses[:, 2], [literal(book, sample) for sample in queries])
    assert guesses[0, 2] == -1 and guesses[0, 3] == -1
    sample = np.array(pair['source'])
    compressed, weights = single_edits(sample, symbols)
    assert weights.sum() == 1536 and (decode(book, compressed)[:, 2] == pair['labels'][0]).all()
    print('PASS: duplicate labels, 22 literal dilation checks, collision and substitutions')


if __name__ == '__main__':
    check()
