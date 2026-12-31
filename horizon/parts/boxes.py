import numpy as np


def solve(H):
    """Return maximum safe box volume and inclusive intervals, or (0, []) if infeasible."""
    H = np.asarray(H)
    if H.ndim != 3 or H.shape[1] != H.shape[2] or H.shape[1] == 0:
        raise ValueError("expected shape (n-1, D, D) with D >= 1")
    if not np.issubdtype(H.dtype, np.integer):
        raise TypeError("expected integer entries")

    size = H.shape[1]
    intervals = [(lo, hi) for lo in range(size) for hi in range(lo, size)]
    widths = [hi - lo + 1 for lo, hi in intervals]
    scores = widths
    parents = []
    for edge in H:
        order = sorted(
            (idx for idx, score in enumerate(scores) if score), key=scores.__getitem__
        )
        full = (1 << len(order)) - 1
        toggles = [0] * (size + 1)
        for rank, idx in enumerate(order):
            lo, hi = intervals[idx]
            bit = 1 << rank
            toggles[lo] |= bit
            toggles[hi + 1] |= bit

        allowed = [full] * size
        covering = 0
        for front, row in enumerate((edge >= 0).tolist()):
            covering ^= toggles[front]
            for rear, unsafe in enumerate(row):
                if unsafe:
                    allowed[rear] &= ~covering

        previous = [-1] * len(intervals)
        updated = [0] * len(intervals)
        for idx, (lo, hi) in enumerate(intervals):
            if lo == hi:
                candidates = full
            candidates &= allowed[hi]
            if candidates:
                best = order[candidates.bit_length() - 1]
                previous[idx] = best
                updated[idx] = widths[idx] * scores[best]
        if not any(updated):
            return 0, []
        parents.append(previous)
        scores = updated

    last = max(range(len(intervals)), key=scores.__getitem__)
    product = scores[last]
    box = [intervals[last]]
    for previous in reversed(parents):
        last = previous[last]
        box.append(intervals[last])
    return product, box[::-1]
