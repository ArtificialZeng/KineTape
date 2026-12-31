import numpy as np


def recover(Y):
    """Return K's diagonal as a pad grid, then right and down edge weights."""
    readings = np.asarray(Y, dtype=float)
    if (
        readings.ndim != 3
        or not readings.shape[0]
        or readings.shape != (readings.shape[0],) * 2 + (3,)
    ):
        raise ValueError("expected shape (L, L, 3) with L >= 1")
    side = readings.shape[0]
    row, col = np.ogrid[:side, :side]
    diagonal = readings[row, col, (col + 2 * row) % 3]
    horizontal = np.empty((side, side - 1))
    vertical = np.empty((side - 1, side))
    for direction, data, across, down in (
        (1, readings, horizontal, vertical),
        (-1, readings.swapaxes(0, 1), vertical.T, horizontal.T),
    ):
        for offset in range(side - 1):
            index = np.arange(side - 1 - offset)
            step = np.arange(2 * index.size + 1)
            signs = 1 - 2 * (step % 2)
            other = (direction * (offset + 1 - step % 2)) % 3
            signed = -signs * data[step // 2, offset + (step + 1) // 2, other]
            edges = signs[:-1] * np.cumsum(signed[:-1] - signed.mean())
            across[index, offset + index] = edges[::2]
            down[index, offset + index + 1] = edges[1::2]
    return diagonal, horizontal, vertical
