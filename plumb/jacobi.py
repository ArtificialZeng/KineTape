"""Recover a Lie bracket from the derivatives of a kinetic metric."""

from itertools import combinations

import numpy as np

I, J = np.triu_indices(6, 1)
TRIPLES = tuple(np.array(list(combinations(range(6), 3))).T)
E = np.zeros((90, 6, 6, 6))
E[:, I, J] = np.eye(90).reshape(90, 15, 6)
E -= E.swapaxes(1, 2).copy()
TRACE = np.einsum("pijj->ip", E)


def design(X):
    """Columns parameterize an alternating bilinear map with six outputs."""
    n = len(X)
    A = np.zeros((n, n, n, 15, 6), dtype=X.dtype)
    for k in range(n):
        W = X[:k, I] * X[k, J] - X[:k, J] * X[k, I]
        A[:k, :, k] = np.einsum("ia,jb->ijab", W, X)
    return (A + A.swapaxes(0, 1)).reshape(-1, 90)


def jac(a, b):
    c = np.einsum("ijl,lkm->ijkm", a, b)
    c = c + c.transpose(1, 2, 0, 3) + c.transpose(2, 0, 1, 3)
    return c[TRIPLES].ravel()


def complete(base, modes):
    """Project out the span of every unknown quadratic monomial."""
    linear = np.stack([jac(b, base) + jac(base, b) for b in modes], axis=1)
    quad = [jac(b, b) for b in modes] + [
        jac(b, c) + jac(c, b) for b, c in combinations(modes, 2)
    ]
    U, s, _ = np.linalg.svd(np.stack(quad, axis=1), full_matrices=False)
    Q = U[:, s > 1.0e-9]
    L = linear - Q @ (Q.T @ linear)
    j = jac(base, base)
    a, _, rank, _ = np.linalg.lstsq(L, Q @ (Q.T @ j) - j, rcond=1.0e-8)
    return base + np.tensordot(a, modes, axes=1), int(rank)


def solve(X, D):
    A = design(X)
    y = D.ravel()
    valid = np.any(A, axis=1)
    scale = np.linalg.norm(A) / np.linalg.norm(TRACE)
    W = np.vstack([A[valid], scale * TRACE])
    y = np.r_[y[valid], np.zeros(6)]
    U, s, Vt = np.linalg.svd(W, full_matrices=False)
    r = int(sum(s > s[0] * 1.0e-9))
    b = Vt[:r].T @ ((U[:, :r].T @ y) / s[:r])
    base = np.tensordot(b, E, axes=1)
    missing = 90 - r
    add = 0
    if 0 < missing <= 15:
        base, add = complete(base, np.tensordot(Vt[r:], E, axes=1))
    return base, r, add, s[r - 1] / s[0]
