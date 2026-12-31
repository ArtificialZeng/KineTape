import numpy as np


def freeze(params, grid):
    count, slots = grid.shape[1:]
    words, rows = np.unique(grid.reshape(-1, slots), axis=0, return_index=True)
    labels = rows % count
    bounds = []
    for axis in params.T:
        middle = axis == np.median(axis)
        cross = grid[middle, None] != grid[~middle]
        bounds.append(int(cross.sum(-1).min(1).max()))
    distances = (words[:, None] != words).sum(2)
    separation = np.where(labels[:, None] != labels, distances, slots + 1).min(1)
    radii = (separation - 1) // 2
    assert radii.min() == 1 and radii.max() <= max(bounds) + 1
    symbols = [np.unique(column) for column in words.T]
    return words, labels, radii, bounds, symbols


def decode(book, queries):
    words, labels, radii, bounds, symbols = book
    limit = max(bounds)
    distance = (queries[:, None] != words).sum(2, dtype=np.int16)
    winner = labels[distance.argmin(1)]
    same = labels == winner[:, None]
    best = distance.min(1)
    next_best = np.where(same, 99, distance).min(1)
    local = (distance <= radii).any(1)
    core = (best <= limit) & (next_best >= best + 3)
    accept = local | core
    pending = (~accept) & (best <= limit + 1) & (next_best > best)
    for slot, choices in enumerate(symbols):
        active = np.flatnonzero(pending & ~accept)
        if not active.size:
            break
        column = words[:, slot]
        fixed = distance[active] - (queries[active, slot, None] != column)
        for value in [*choices, -1]:
            repaired = fixed + (column != value)
            near = repaired.min(1)
            rival = np.where(same[active], 99, repaired).min(1)
            accept[active] |= (near <= limit) & (rival >= near + 3)
    return np.stack([np.where(mask, winner, -1) for mask in
                     (best <= 1, local, accept, next_best > best, core)], axis=1)
