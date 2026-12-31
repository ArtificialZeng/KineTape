"""Direct inverse for the ideal prescribed transfer, independent of the simulator.
Y[i] is site i's free response at four phases, normalized by the stroke height.
Reverse the time of descending histories first. Units are N/m."""

import numpy as np

from .motion import profiles, roles

PHASES = np.array([0.07, 0.30, 0.54, 0.79])


def recover(Y, offset):
    L = len(offset)
    color = ((np.arange(L)[:, None] + offset) % 3).ravel()
    side = roles(L)
    basis = np.column_stack((np.ones(4), profiles(PHASES)))
    coeff = np.linalg.solve(basis, Y.T).T
    ground = coeff.sum(axis=1)
    total = -coeff[:, 1:]
    edges = {}
    hidden = []

    def other(i):
        j = i % L
        v = i + 1 if j % 2 else i - 1
        return v if 0 <= v < L * L and v // L == i // L and side[i] == side[v] else i

    for i in range(L * L - L):
        j = i + L
        # At least one end sees this color on no other moving neighbor.
        if color[other(i)] != color[j]:
            edges[i, j] = total[i, color[j]]
        else:
            assert color[other(j)] != color[i]
            edges[i, j] = total[j, color[i]]
    for i in range(L * L):
        j = i + 1
        if j % L == 0:
            continue
        if side[i] != side[j]:
            edges[i, j] = -coeff[i, 0]
        elif color[i] == color[j]:
            hidden.append((i, j))
        else:
            w = total[i, color[j]]
            for v in (i - L, i + L):
                if 0 <= v < L * L and color[v] == color[j]:
                    w -= edges[min(i, v), max(i, v)]
            edges[i, j] = w
    return ground, edges, hidden


def force(model, z):
    """Return the unique elastic action, or a separating ambiguous edge."""
    ground, edges, hidden = model
    for i, j in hidden:
        if z[i] != z[j]:
            raise ValueError(f"unobserved spring {i, j} changes the action")
    u = ground * z
    for (i, j), w in edges.items():
        f = w * (z[i] - z[j])
        u[i] += f
        u[j] -= f
    return u
