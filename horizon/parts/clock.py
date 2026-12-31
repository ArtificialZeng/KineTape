import numpy as np


def first_hit_histogram(H):
    """Return exact nonzero first-hit counts by sample, plus -1 for no hit."""
    H = np.asarray(H)
    if H.ndim != 3 or H.shape[1] != H.shape[2] or not H.shape[1]:
        raise ValueError("expected shape (n-1, D, D) with D > 0")
    if H.dtype.kind not in "iu":
        raise TypeError("expected integer sample indices")

    edges, profiles, _ = H.shape
    events = {}
    for edge, front, rear in np.argwhere(H >= 0).tolist():
        sample = int(H[edge, front, rear])
        events.setdefault(sample, []).append((edge, front, rear))

    remaining = profiles ** (edges + 1)
    if not events:
        return {-1: remaining}

    allowed = np.ones(H.shape, dtype=object)
    changed = [False] * edges
    messages = np.ones((edges + 1, profiles), dtype=object)
    for car in range(1, edges):
        messages[car].fill(profiles ** (edges - car))

    cursor = 0
    counts = {}
    for sample in sorted(events):
        batch = events[sample]
        if abs(cursor - batch[-1][0]) < abs(cursor - batch[0][0]):
            batch.reverse()
        removed = 0
        for edge, front, rear in batch:
            while cursor < edge:
                left = messages[cursor]
                messages[cursor + 1] = (
                    left @ allowed[cursor] if changed[cursor] else sum(left)
                )
                cursor += 1
            while cursor > edge:
                right = messages[cursor + 1]
                messages[cursor] = (
                    allowed[cursor] @ right if changed[cursor] else sum(right)
                )
                cursor -= 1
            removed += messages[edge, front] * messages[edge + 1, rear]
            allowed[edge, front, rear] = 0
            changed[edge] = True
        if removed:
            counts[sample] = removed
            remaining -= removed
            if not remaining:
                break
    counts[-1] = remaining
    return counts
