import numpy as np


def guards(readings, templates, hypotheses, nearest=False):
    distances = np.count_nonzero(templates[:, :len(readings)] != readings, axis=1)
    possible = np.flatnonzero(distances <= 1)
    if nearest:
        possible = [np.argmin(distances)]
    if not len(possible):
        return tuple(index for index in range(64) if index % 8)
    return tuple(sorted(cart + 1 for index in possible
                        for cart in hypotheses[index] if cart % 8 != 7))


def requests(positions, guarded, reserve=0.20):
    desired = np.full(64, 0.85)
    followers = np.asarray(guarded, dtype=int)
    gaps = positions[followers - 1, 0] - positions[followers, 0]
    desired[followers] = np.clip(4 * (gaps - 0.36 - reserve), 0, 0.85)
    return desired
