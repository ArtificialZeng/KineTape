"""Use calibrated strokes as a finite diagnostic code. Stop at a usable pair."""

from itertools import combinations

import numpy as np

from .policy import READ, STOP, angle, invert, product_matrix
from .trim import refine, short

RADIUS = 0.10  # degrees per three-command observation
MASKS = [S for n in range(2, 7) for S in combinations(range(6), n)]


def possible(masks, columns, packet, Q):
    misses = [
        angle(product_matrix(columns, [p for p in packet if p[0] in S]).T @ Q)
        for S in masks
    ]
    return [S for S, d in zip(masks, misses, strict=True) if d <= RADIUS]


def usable(masks, C):
    if not masks:
        return None
    common = sorted(set.intersection(*(set(S) for S in masks)))
    eligible = []
    for i, j in combinations(common, 2):
        a, b = C[i], C[j]
        p = np.linalg.norm(a)
        q = np.linalg.norm(b)
        if min(p, q) >= 0.65 and abs(a @ b) <= 0.9 * p * q:
            eligible.append((np.linalg.norm(np.cross(a, b)), i, j))
    return max(eligible)[1:] if eligible else None


def complete(goal, columns, node, send, read, blind=False):
    """Called after the unobserved root. At most five additional readings."""
    log = {"gaps": [], "families": [], "actions": []}

    def measure(kind):
        R = read(kind)
        log["gaps"].append(angle(R.T @ goal))
        return R

    def issue(word):
        log["actions"].append(len(word))
        if word:
            send(word)

    R = measure("endpoint")
    if log["gaps"][-1] <= STOP:
        return log
    if blind:
        for h in range(5):
            if h:
                R = measure("retry")
            if log["gaps"][-1] <= STOP:
                break
            issue(refine(goal, columns, node, R))
        return log
    masks = MASKS
    pending = []
    for group in ((0, 2, 4), (1, 3, 5)):
        packet = [(j, READ) for j in group]
        pending.extend(packet)
        issue(packet)
        Q = measure("packet")
        masks = possible(masks, columns, packet, R.T @ Q)
        log["families"].append(["".join(map(str, S)) for S in masks])
        R = Q
        pair = usable(masks, columns)
        if pair is not None or not masks:
            break
    close = invert(pending)
    if pair is None:
        issue(close)
        return log
    log["pair"] = pair
    # Every port in the measured packets has known status if its contribution
    # is separated. Use the first feasible prediction for the inverse strokes.
    R = R @ product_matrix(columns, [p for p in close if p[0] in masks[0]])
    for h in range(3):
        if h:
            R = measure("retry")
            if log["gaps"][-1] <= STOP:
                break
        issue(close + short(*pair, R.T @ goal, columns))
        close = []
    return log
