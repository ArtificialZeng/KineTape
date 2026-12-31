"""Calibrate symmetric nearest-neighbour vertical mechanics with four masks."""

import numpy as np

TILE = np.array([[0, 1, 2, 3], [2, 3, 0, 1], [3, 1, 2, 0], [2, 0, 3, 1]])
H4 = np.array([[1, 1, 1, 1], [1, -1, 1, -1], [1, 1, -1, -1], [1, -1, -1, 1]])


def grid(L):
    i, j = np.indices((L, L))
    labels = TILE[i % 4, j % 4].ravel()
    ids = np.arange(L * L).reshape(L, L)
    edges = [
        tuple(map(int, p))
        for arr in (ids, ids.T)
        for p in zip(arr[:, :-1].ravel(), arr[:, 1:].ravel())
    ]
    return labels, edges


def decode(y):
    """y contains 4 force columns divided by commanded displacement.
    Return dense K for readability. The coefficients have O(n) support.
    """
    n = len(y)
    color, edges = grid(int(n**0.5))
    if len(color) != n or np.shape(y) != (n, 4):
        raise ValueError("need L² by 4")
    sums = np.asarray(y) @ H4.T / 4
    K = np.diag(sums[np.arange(n), color])
    neighbors = [[[] for _ in range(4)] for i in range(n)]
    for i, j in edges:
        neighbors[i][color[j]].append(j)
        neighbors[j][color[i]].append(i)
    for i, j in edges:
        options = []
        for u, v in [(i, j), (j, i)]:
            others = neighbors[u][color[v]]
            if len(others) == 1:
                options.append((1, sums[u, color[v]]))
            else:
                w = others[0] if others[1] == v else others[1]
                if len(neighbors[w][color[u]]) == 1:
                    options.append((2, sums[u, color[v]] - sums[w, color[u]]))
        size = min(t for t, _ in options)
        same = [v for t, v in options if t == size]
        K[i, j] = K[j, i] = sum(same) / len(same)
    return K


def extension(K, active, h):
    """Coordinates required for a contact set. Other motors stay off."""
    passive = ~active
    x = np.full(len(K), float(h))
    if passive.any():
        x[passive] = np.linalg.solve(
            K[np.ix_(passive, passive)], -K[passive][:, active] @ x[active]
        )
    u = K @ x
    u[passive] = 0.0
    return x, u


def handoff(K, forces, h):
    """Lift, then close, transfer, withdraw. No reads from the plant."""
    supports = [p > 0 for p in forces]
    poses = []

    def frame(active, p, z):
        x, u = extension(K, active, z)
        poses.append((x, p, u + p))

    frame(supports[0], forces[0], 0.0)
    for j, a in enumerate(supports):
        if j:
            both = a | supports[j - 1]
            frame(both, forces[j - 1], h)
            frame(both, forces[j], h)
        frame(a, forces[j], h)
    return np.stack(poses)
