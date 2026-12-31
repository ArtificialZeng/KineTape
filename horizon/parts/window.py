from operator import index

import numpy as np


def solve(H, k):
    """Return a safe background and a maximum set of k-spaced single-site flips."""
    k = index(k)
    if k < 2:
        raise ValueError("k must be at least 2")
    H = np.asarray(H)
    if H.ndim != 3 or H.shape[1] != H.shape[2] or not H.shape[1]:
        raise ValueError("expected shape (n-1, D, D) with D positive")

    scores = dict.fromkeys(range(H.shape[1]), (0, k))
    history = []
    for edge, samples in enumerate(H):
        unsafe = samples >= 0
        flip_front = np.where(unsafe.any(axis=0), unsafe.argmax(axis=0), -1).tolist()
        flip_rear = np.where(unsafe.any(axis=1), unsafe.argmax(axis=1), -1).tolist()
        updated = {}
        parents = {}
        for front, rank in scores.items():
            count, neg_last = rank
            for rear, blocked in enumerate(unsafe[front].tolist()):
                if blocked:
                    continue
                candidate, choice = rank, None
                if edge + neg_last >= k and flip_front[rear] >= 0:
                    candidate = (count + 1, -edge)
                    choice = (edge, flip_front[rear])
                elif edge + 1 + neg_last >= k and flip_rear[front] >= 0:
                    candidate = (count + 1, -edge - 1)
                    choice = (edge + 1, flip_rear[front])
                if rear not in updated or candidate > updated[rear]:
                    updated[rear] = candidate
                    parents[rear] = (front, choice)
        if not updated:
            raise ValueError("no safe background exists")
        scores = updated
        history.append(parents)

    background = [max(scores, key=scores.get)]
    choices = []
    for parents in reversed(history):
        front, choice = parents[background[-1]]
        background.append(front)
        if choice is not None:
            choices.append(choice)
    return background[::-1], dict(reversed(choices))
