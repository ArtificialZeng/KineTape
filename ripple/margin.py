"""Distance to an allocation change with the task path and cut fixed."""

import numpy as np


def obstruction(scores, order, cut):
    """Widest off-path connection to a retained task equation in any view."""
    off = np.setdiff1d(np.arange(scores.shape[1]), order)
    graph = scores[:, off][:, :, off]
    risk = scores[:, off][:, :, order[cut:]].max(axis=-1)
    for _ in range(len(off) - 1):
        risk = np.maximum(risk, np.minimum(graph, risk[:, None, :]).max(axis=-1))
    return risk.max(axis=0)
