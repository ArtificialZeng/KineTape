"""Exact integer rank witness for the six-axis inverse problem. Optional SymPy."""

from functools import reduce
from itertools import combinations
from math import lcm

import numpy as np
from sympy import Matrix
from sympy.polys.matrices import DomainMatrix

from .jacobi import design


def bracket():
    """Coordinates are linear velocity, then angular velocity. Unit mass and inertia."""
    u = np.eye(6, dtype=int)[:, :3]
    w = np.eye(6, dtype=int)[:, 3:]
    b = np.cross(w[:, None], u[None, :])
    return np.concatenate(
        [b - b.swapaxes(0, 1), np.cross(w[:, None], w[None, :])], axis=2
    )


def jac(a, b):
    c = np.einsum("ijl,lkm->ijkm", a, b)
    c = c + c.transpose(1, 2, 0, 3) + c.transpose(2, 0, 1, 3)
    return c[tuple(np.array(list(combinations(range(6), 3))).T)].ravel()


def rank(rows):
    return DomainMatrix.from_Matrix(Matrix(np.asarray(rows).tolist())).rank()


def witness(X):
    assert Matrix(X).det() != 0
    i, j = np.triu_indices(6, 1)
    e = np.zeros((90, 6, 6, 6), dtype=int)
    e[:, i, j] = np.eye(90, dtype=int).reshape(90, 15, 6)
    e = e - e.swapaxes(1, 2)
    a = design(X)
    tr = np.einsum("pijj->ip", e)
    base = bracket()
    assert not np.any(jac(base, base))
    assert not np.any(np.einsum("ijj->i", base))
    modes = []
    for v in Matrix(np.vstack([a, tr])).nullspace():
        scale = reduce(lcm, (int(x.q) for x in v))
        modes.append(np.tensordot(np.array(list(v * scale), dtype=object), e, axes=1))
    linear = [jac(b, base) + jac(base, b) for b in modes]
    quad = [jac(b, b) for b in modes] + [
        jac(b, c) + jac(c, b) for b, c in combinations(modes, 2)
    ]
    return rank(a), 90 - len(modes), rank(quad), rank(linear + quad)


if __name__ == "__main__":
    X = np.random.default_rng(148).integers(-1, 2, (6, 6))
    print(X, witness(X))
