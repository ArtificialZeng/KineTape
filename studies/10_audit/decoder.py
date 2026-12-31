import numpy as np
from scipy.spatial.distance import cdist


def compact(words):
    groups = words.transpose(1, 0, 2, 3).reshape(65, -1, 24)
    blocks = [np.unique(group, axis=0, return_counts=True) for group in groups]
    rows = np.concatenate([block[0] for block in blocks])
    labels = np.repeat(np.arange(65), [len(block[0]) for block in blocks])
    return rows, labels, np.concatenate([block[1] for block in blocks])


def distances(query, rows):
    return np.rint(24 * cdist(query, rows, 'hamming')).astype('i1')


def certificate(book):
    rows, labels, _ = book
    matrix = distances(rows, rows)
    matrix[labels[:, None] == labels] = 25
    left, right = np.unravel_index(matrix.argmin(), matrix.shape)
    return dict(size=len(rows), distance=int(matrix[left, right]),
                pair=[int(labels[index]) - 1 for index in (left, right)],
                traces=rows[[left, right]].tolist())


def score(test, book, radius):
    query, actual, weights = test
    rows, labels, _ = book
    matrix = distances(query, rows)
    closest = np.minimum.reduceat(matrix, np.flatnonzero(np.r_[True, np.diff(labels) != 0]), axis=1)
    supported = closest <= radius
    accepted = supported.sum(1) == 1
    correct = supported[np.arange(len(actual)), actual]
    return {name: int(weights[mask].sum()) for name, mask in
            [('correct', accepted & correct), ('wrong', accepted & ~correct), ('reject', ~accepted)]}
