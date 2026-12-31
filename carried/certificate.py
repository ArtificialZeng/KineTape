"""Finite code certificate for the two theorems. No physics simulation."""

import json

import numpy as np

from .code import block, design
from .minimal import keep, masks, solve


def certify():
    data = {}
    roles = design(16).argmax(1).reshape(16, 16)
    assert np.array_equal(roles, np.tile(roles[:8, :8], (2, 2)))
    for variant, P in [("signed", design(16)), ("ternary", masks(16))]:
        bound = 0.0
        det = []
        for i, j in np.ndindex(8, 8):
            assert len(set(roles[i : i + 3, j : j + 3].flat)) == 4
            if (i + j) % 2:
                continue
            c, s, B = block(i + 2, j + 2)
            if variant == "ternary":
                B[B < 0] = 0.5
            for (u, v), slot in zip(c, s):
                assert P[16 * u + v, slot] == 0
                for x, y in [(u + 1, v), (u - 1, v), (u, v + 1), (u, v - 1)]:
                    assert (P[16 * x + y, slot] != 0) == ((x, y) in c)
            det.append(abs(np.linalg.det(B)))
            bound = max(bound, np.linalg.norm(np.linalg.inv(B), ord=np.inf))
        data[variant] = {"min_abs_det": min(det), "max_inverse_abs_row_sum": bound}
    # A non-periodic open crop with boundary masking.
    L = 19
    N = L * L
    P = masks(L)
    K = np.diag(400.0 + np.arange(N))
    for i in range(N):
        for j in (i + 1, i + L):
            if j < N and (j - i == L or j % L):
                K[i, j] = K[j, i] = -1.0 - (i + j) % 37
    Y = K @ P
    valid = keep(L)
    assert valid.sum() == 3 * N - 2 * L and not valid[P == 1].any()
    Y[~valid] = np.nan
    diag, edges = solve(Y)
    assert len(edges) == 2 * N - 2 * L
    err = max(
        np.max(abs(diag - K.diagonal())),
        max(abs(g - K[i, j]) for (i, j), g in edges.items()),
    )
    assert err < 1e-10
    data["minimal"] = {
        "side": L,
        "retained": int(valid.sum()),
        "unknowns": 3 * N - 2 * L,
        "max_abs_error": err,
    }
    return data


if __name__ == "__main__":
    print(json.dumps(certify(), indent=2))
