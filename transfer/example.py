"""No simulator. Deliberately different models, indistinguishable transfer."""

import json

import numpy as np

from relay.model import grid

from .local import PHASES, force, recover
from .motion import assignment, offsets, profiles, roles


def example():
    L = 12
    n = L * L
    A = np.diag(150.0 + np.arange(n) % 97)
    for i, j in grid(L)[1]:
        w = 80 + (i + 2 * j) % 100
        A[i, i] += w
        A[j, j] += w
        A[i, j] = A[j, i] = -w

    def readings(K, method):
        x = profiles(PHASES)[:, assignment(L, method)].T
        B = roles(L)
        return np.where(
            B[:, None],
            K @ np.where(B[:, None], x, 1.0),
            K @ np.where(B[:, None], 1.0, x),
        )

    full = recover(readings(A, "coded"), offsets(L, "coded"))
    partial = recover(readings(A, "aligned"), offsets(L, "aligned"))
    assert not full[2] and len(partial[2]) == 60
    C = A.copy()
    for i, j in partial[2]:
        C[i, i] += 100
        C[j, j] += 100
        C[i, j] -= 100
        C[j, i] -= 100
    z = np.zeros(n)
    z[[0, L - 1, n - L, n - 1]] = 0.018
    target = force(partial, z)
    assert np.allclose(target, C @ z) and np.allclose(target, A @ z)
    assert np.allclose(readings(A, "aligned"), readings(C, "aligned"))
    z[0] = 0
    z[1] = 0.018
    try:
        force(partial, z)
    except ValueError as e:
        rejection = str(e)
    else:
        raise AssertionError("missing ambiguity")
    assert np.allclose(force(full, z), A @ z)
    return {
        "side": L,
        "tied": len(partial[2]),
        "difference_per_tied_N_m": 100,
        "transfer_reading_difference_N_m": float(
            abs(readings(A, "aligned") - readings(C, "aligned")).max()
        ),
        "corners_force_difference_N": float(
            abs(
                (C - A)
                @ np.where(np.isin(np.arange(n), [0, L - 1, n - L, n - 1]), 0.018, 0)
            ).max()
        ),
        "changed_target_difference_N": float(abs((C - A) @ z).max()),
        "rejection": rejection,
        "temporal_condition": float(
            np.linalg.cond(np.column_stack((np.ones(4), profiles(PHASES))))
        ),
    }


if __name__ == "__main__":
    print(json.dumps(example(), indent=2))
