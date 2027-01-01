"""Score the mass column of each possible grip on measured empty motion."""

import numpy as np

from .identify import dd, record
from .load import design


def choose(raw, model):
    parent, _, h, w = model
    q, R, _ = record(raw)
    scores = []
    for _, T, L, _ in design(q, R, h, w, parent):
        G = dd(T @ L)
        strengths = []
        for j in range(3):
            M = np.delete(G, j, axis=1).reshape(-1, L.shape[2])
            y = M[:, 0]
            X = M[:, 1:]
            strengths.append(
                np.linalg.norm(y - X @ np.linalg.lstsq(X, y, rcond=1.0e-8)[0])
                / np.sqrt(len(G))
            )
        scores.append(min(strengths))
    return int(np.argmax(scores)), scores
