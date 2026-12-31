"""Localize a matching of weakened couplings despite arbitrary anchor changes."""

import numpy as np


def stripes(side):
    row, col = np.indices((side, side))
    return 1 - 2 * np.stack((col.ravel() % 2, row.ravel() % 2), axis=1)


def repair(old, readings, eps=1.0):
    """old: clipped four-mask estimate. readings: measured force / amplitude.
    eps bounds per-measurement force error divided by pose amplitude.
    """
    L = int(len(old) ** 0.5)
    P = stripes(L)
    new = readings * P
    dz = (readings - old @ P) * P
    clue = (dz[:, 0] - dz[:, 1]) / 2
    tag = np.sign(clue) * (abs(clue) > 9 * eps + 1e-9)
    corrected = old.copy()
    # Every incident coupling contributes once with each sign.
    np.fill_diagonal(corrected, new.mean(1))
    changes = []
    for axis, lines in [
        (-1, np.arange(L * L).reshape(L, L)),
        (1, np.arange(L * L).reshape(L, L).T),
    ]:
        for line in lines:
            marked = line[tag[line] == axis]
            if len(marked) % 2 or (np.diff(marked)[::2] != line[1] - line[0]).any():
                raise ValueError("not a resolved matching")
            for i, j in marked.reshape(-1, 2):
                if abs(clue[i] - clue[j]) > 18 * eps + 1e-8:
                    raise ValueError("inconsistent loss")
                amount = (abs(clue[i]) + abs(clue[j])) / 2
                corrected[i, j] = corrected[j, i] = min(0.0, old[i, j] + amount)
                changes.append((int(i), int(j)))
    if (corrected.sum(1) <= 0).any():
        raise ValueError("unresolved anchor")
    return corrected, changes


def blind_square():
    # Around one isolated square, lose d on each edge, gain 2d at each anchor.
    # Net diagonal change zero. Both stripes are annihilated.
    P = stripes(2)
    difference = np.array(
        [[0, 1, 1, 0], [1, 0, 0, 1], [1, 0, 0, 1], [0, 1, 1, 0]], float
    )
    return difference @ P, difference @ np.ones(4)
