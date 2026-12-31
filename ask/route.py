"""The first elastic measurement routes the second. At most two per decision."""

import numpy as np

M = 8
DELTA = 0.20
WEIGHT = 1.2 * 9.81
P = 6.9 - 3 * DELTA * np.arange(M)
Q = 10.0 + 3 * DELTA * np.arange(M)
CENTERS = Q - DELTA - P
TOL = 0.15


def route(g, p=P, q=Q, delta=DELTA):
    """Possibly one test can beat the best guaranteed fallback."""
    gates = g + p
    fallback = np.maximum(gates, q)
    k = int(fallback.argmin())
    b = fallback[k]
    live = np.flatnonzero((gates < b) & (q - delta < b))
    if len(live) > 1:
        raise ValueError("overlapping station bands")
    return k, int(live[0]) if live.size else None


def choose(g, fallback, station=None, x=None, p=P, q=Q):
    if station is not None and max(g + p[station], q[station] + x) < max(
        g + p[fallback], q[fallback]
    ):
        return station, True
    return fallback, False


def scores(g, x, p=P, q=Q):
    base = np.maximum(g + p, q)
    return np.stack((base, np.maximum(g + p, q + x)), axis=1)
