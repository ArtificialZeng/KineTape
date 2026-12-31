import hashlib
import itertools
import json
import os
from pathlib import Path

import numpy as np

from decoder import decode, freeze


HERE = Path(__file__).resolve().parent
METHODS = ['global', 'local', 'margin', 'unique_nn']
ALPHABET = np.arange(65, dtype=np.int16)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def single_edits(sample, symbols):
    edits, weights = [], []
    for slot, choices in enumerate(symbols):
        other = np.setdiff1d(ALPHABET, np.append(choices, sample[slot]))
        for value in choices:
            if value != sample[slot]:
                edits.append((slot, int(value)))
                weights.append(1)
        edits.append((slot, int(other[0])))
        weights.append(len(other))
    variants = np.tile(sample, (len(edits), 1))
    positions, values = zip(*edits)
    variants[np.arange(len(edits)), positions] = values
    assert sum(weights) == 24 * 64
    return variants, np.array(weights)


def directed_pairs(sample, words, labels):
    distance = (sample != words).sum(1)
    first = labels[distance.argmin()]
    target = words[np.where(labels == first, 99, distance).argmin()]
    slots = np.flatnonzero(sample != target)
    pairs = np.array(list(itertools.combinations(slots, 2)))
    variants = np.tile(sample, (len(pairs), 1))
    if len(pairs):
        variants[np.arange(len(pairs))[:, None], pairs] = target[pairs]
    return variants, np.ones(len(variants), dtype=int)


def score(predictions, gold, weights):
    right = predictions == gold
    wrong = (predictions != gold) & (predictions >= 0)
    return np.stack([weights @ mask for mask in (right, wrong, predictions < 0)], axis=1)


def compare(book, clean, truth, mode):
    words, labels, _, _, symbols = book
    unique, inverse = np.unique(clean, axis=0, return_inverse=True)
    cache = []
    for sample in unique:
        if mode == 'single':
            variants, weights = single_edits(sample, symbols)
        elif mode == 'directed_two':
            variants, weights = directed_pairs(sample, words, labels)
        else:
            variants, weights = sample[None], np.ones(1, dtype=int)
        predictions = decode(book, variants)[:, :len(METHODS)]
        cache.append((variants, predictions, weights))
    totals, failures, errors = [], [], []
    for index, (source, gold) in enumerate(zip(inverse.reshape(-1), truth)):
        variants, predictions, weights = cache[source]
        totals.append(score(predictions, gold, weights))
        for row in np.flatnonzero(predictions[:, 2] != gold):
            examples = failures if predictions[row, 2] < 0 else errors
            if len(examples) >= 3:
                continue
            changed = np.flatnonzero(variants[row] != clean[index])
            distance = (variants[row] != words).sum(1)
            examples.append(dict(layout=index // 65, label=int(gold),
                                 edits=[[int(slot), int(variants[row, slot])] for slot in changed],
                                 answer=int(predictions[row, 2]), multiplicity=int(weights[row]),
                                 min_distance=int(distance.min()),
                                 nearest_labels=np.unique(labels[distance == distance.min()]).tolist()))
    stats = np.array(totals)
    assert np.all(stats.sum(2) == stats[:, :1].sum(2))
    output = dict(total=int(stats[:, 0].sum()), margin_reject_examples=failures,
                  margin_wrong_examples=errors)
    for name, rows in zip(METHODS, stats.transpose(1, 0, 2)):
        correct, wrong, rejected = rows.sum(0).tolist()
        robust = (rows[:, 1:] == 0).all(1)
        output[name] = dict(correct=correct, wrong=wrong, rejected=rejected,
                            traces_all_correct=int(robust.sum()),
                            traces_any_wrong=int((rows[:, 1] > 0).sum()),
                            worst_layout_all_correct=int(robust.reshape(-1, 65).sum(1).min()))
    return output


def label_distances(book, clean, truth):
    words, labels = book[:2]
    dist = (clean[:, None] != words).sum(2)
    same = truth[:, None] == labels
    near = np.where(same, dist, 99).min(1)
    rival = np.where(same, 99, dist).min(1)
    return dict(own_distance_hist=np.bincount(near).tolist(),
                rival_distance_hist=np.bincount(rival).tolist(),
                margin_hist=np.bincount(rival - near).tolist(),
                clean_core_correct=int(((rival - near >= 3) & (near <= max(book[3]))).sum()))


def grid_pair(book):
    words, labels = book[:2]
    distances = (words[:, None] != words).sum(2)
    distances[labels[:, None] == labels] = 99
    left, right = np.unravel_index(distances.argmin(), distances.shape)
    differing = np.flatnonzero(words[left] != words[right])
    assert len(differing) == 3
    attacked = words[left].copy()
    attacked[differing[:2]] = words[right, differing[:2]]
    assert (decode(book, attacked[None])[0, :4] == labels[right]).all()
    return dict(labels=[int(labels[left]), int(labels[right])],
                source=words[left].tolist(), target=words[right].tolist(),
                edited_slots=differing[:2].tolist(), attacked=attacked.tolist())


def main():
    path = Path(os.environ['KINETAPE_ROOT']) / 'results' / 'shared_transfer.npz'
    assert digest(HERE / 'decoder.py') == 'e70a0ff127f7557b4a8f6c9f5496fabe887d8a12fea2246f5c59447ead3cc717'
    with np.load(path, allow_pickle=False) as data:
        grid = data['grid_counts']
        assert grid.shape == (27, 65, 24)
        book = freeze(data['grid'], grid)
        words, labels, radii, bounds, _ = book
        assert np.array_equal(decode(book, grid.reshape(-1, 24)),
                              np.repeat((np.arange(1755) % 65)[:, None], 5, axis=1))
        report = dict(input_sha256=digest(path), decoder_sha256=digest(HERE / 'decoder.py'),
                      protocol_sha256=digest(HERE / 'FREEZE.md'), templates=len(words),
                      grid_shape=list(grid.shape), interpolation_bounds=bounds,
                      local_radius_hist=np.bincount(radii).tolist(), grid_collision=grid_pair(book))
        report['grid_single'] = compare(book, grid.reshape(-1, 24), np.arange(1755) % 65, 'single')
        assert all(report['grid_single'][name]['correct'] == 1755 * 24 * 64 for name in METHODS)
        unseen = data['test_counts']
        assert unseen.shape == (24, 65, 24) and unseen.max() <= 64
    clean = unseen.reshape(-1, 24)
    truth = np.tile(np.arange(65), len(unseen))
    report['unseen'] = label_distances(book, clean, truth)
    for mode in ['clean', 'single', 'directed_two']:
        report[mode] = compare(book, clean, truth, mode)
        print(mode, report[mode]['total'], report[mode]['margin'], flush=True)
    assert report['single']['total'] == 1560 * 24 * 64
    assert report['clean']['global']['correct'] == 1527
    (HERE / 'result.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
