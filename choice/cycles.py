"""Universal peak observability on a known bipartite candidate graph."""

from collections import deque

import numpy as np

from relay.model import grid


def obstruction(colors, edges, selected):
    """Return a cycle with a possibly peak-changing turn, or None.

    Nonnegative weights and independent positive grounds. Indices are zero based.
    A witness is structural and need not dominate on a particular measured body.
    """
    adj = [set() for _ in colors]
    selected = set(selected)
    for u, v in edges:
        if bool(colors[u]) == bool(colors[v]):
            raise ValueError("same-side edge is invisible during this transfer")
        adj[u].add(v)
        adj[v].add(u)
    for i, neighbors in enumerate(adj):
        on = neighbors & selected
        off = neighbors - selected
        if not on or not off or (i not in selected and len(on) < 2):
            continue
        # In G minus i, can an on-neighbor reach an off-neighbor?
        prev = {u: i for u in on}
        queue = deque(sorted(on))
        while queue:
            u = queue.popleft()
            if u in off:
                cycle = [i, u]
                while u != i:
                    u = prev[u]
                    cycle.append(u)
                return cycle
            for v in sorted(adj[u]):
                if v != i and v not in prev:
                    prev[v] = u
                    queue.append(v)
    return None


def reversal():
    """The same measured rows on a 3x3 array, opposite best supports."""
    K = []
    for strong in [{(0, 1), (3, 4)}, {(0, 3), (1, 4)}]:
        mat = np.diag([3, 2, 6, 2, 6, 1, 6, 1, 6])
        for u, v in grid(3)[1]:
            weight = 1 + int((u, v) in strong)
            mat[u, u] += weight
            mat[v, v] += weight
            mat[u, v] = mat[v, u] = -weight
        K.append(mat)
    support = np.zeros((9, 2), dtype=int)
    support[[0, 1, 7], 0] = 1
    support[[0, 3, 5], 1] = 1
    # Unit height, unit reaction at each active pad.
    return np.array(K), abs(np.array(K) @ support + support).max(axis=1)


if __name__ == "__main__":
    print(reversal()[1])
