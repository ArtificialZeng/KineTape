"""Decode the comparability graph and orient its unbranched segments."""

import itertools
from functools import lru_cache

import numpy as np


def related(parent):
    reach = np.eye(len(parent), dtype=bool)
    for j in range(len(parent)):
        i = parent[j]
        while i != -1:
            if reach[i, j]:
                raise ValueError("cycle")
            reach[i, j] = True
            i = parent[i]
    return reach


def groups(adj):
    return sorted({tuple(np.flatnonzero(np.all(adj == row, axis=1))) for row in adj})


def sequence(group, external, D, active):
    """Place a candidate first. Derivatives internal to its suffix should vanish."""
    base = tuple(external)

    @lru_cache(None)
    def dp(remaining):
        if not remaining:
            return 0.0, ()
        tail = list(remaining + base)
        best = (np.inf, ())
        for k in remaining:
            if not active[k] and any(active[j] for j in remaining):
                continue
            score = np.linalg.norm(D[:, :, :, k][:, tail][:, :, tail]) ** 2
            nxt, order = dp(tuple(i for i in remaining if i != k))
            best = min(best, (score + nxt, (k,) + order))
        return best

    return dp(group)[1]


def infer(empty, loaded, active, threshold=1.0e-5):
    n = len(active)
    # Both signs of a coupling matter.
    combine = np.maximum(abs(empty.mass), abs(loaded.mass))
    adj = (combine > threshold) | np.eye(n, dtype=bool)
    D = np.stack([empty.derivative, loaded.derivative])
    labels = np.arange(n)
    partition = groups(adj)
    chains = []
    for group in partition:
        k = group[0]
        below = adj[k] & (adj.sum(axis=1) < sum(adj[k]))
        chains.append(sequence(group, labels[below], D, active))
    parent = np.full(n, -1)
    for chain in chains:
        i = chain[0]
        upstream = [t for t in chains if adj[i, t[0]] and sum(adj[t[0]]) > sum(adj[i])]
        if upstream:
            parent[i] = min(upstream, key=lambda c: sum(adj[c[0]]))[-1]
        for i, j in itertools.pairwise(chain):
            parent[j] = i
    return parent, adj, chains
