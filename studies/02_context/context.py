"""Types, globally balanced probes, and a speed-only, clocked following law."""

import numpy as np


def cycle(types, order):
    radix = types ** (order - 1)
    unused, stack, tour = [types] * radix, [0], []
    while stack:
        node = stack[-1] % radix
        if unused[node]:
            unused[node] -= 1
            stack.append(node * types + unused[node])
        else:
            tour.append(stack.pop() % types)
    return np.array(tour[-2::-1])


def lanes(types, order):
    differences = cycle(types, order - 1)
    path = np.r_[0, differences, differences[:order - 2]].cumsum()
    return (path + np.arange(types)[:, None]) % types


def schedule(types, order, width):
    assert types in (2, 4, 8) and order * width % 4 == 0
    cuts = {2: [1], 4: [1, 2, 3], 8: [1, 2, 4, 7]}[types]
    axes = np.array([[(mask & label).bit_count() % 2 for label in range(types)]
                     for mask in cuts], dtype=bool)
    period = np.stack([axes, ~axes], axis=1).reshape(-1, types)
    if types == 4 and width % 12 == 2:
        bulk = np.tile(period, ((width - 2) // 6, 1))
        period = np.vstack([bulk, axes[:2], ~axes[:2], bulk])
    return np.resize(period, (order * width, types))


def observe(layout, rows, width, faults, ring=True, follow=True):
    source = np.asarray(faults)[:, None] == np.arange(layout.size)
    governed = source.copy()
    pending = np.zeros_like(source)
    counts = []
    for tick, row in enumerate(rows, 1):
        command = np.where(row[layout.ravel()], 85, 35).astype(np.int16)
        speed = np.minimum(command, np.where(governed, 48, 85).astype(np.int16))
        counts.append((speed > 60).sum(axis=1))
        pending |= (2 * speed > 83) & (2 * speed < 133)
        if tick % width == 0 and follow:
            governed = np.roll(pending, 1, axis=1)
            if not ring:
                governed[:, ::layout.shape[1]] = False
            governed |= source
            pending.fill(False)
    return np.stack(counts, axis=1)
