"""Minimal static coordinates for an unknown mass distribution on a known tree."""

import numpy as np

from stranger.sense import norm


def basis(w):
    a = w / norm(w)
    b = np.cross(a, np.eye(3)[np.argmin(abs(a))])
    b /= norm(b)
    return np.array([b, np.cross(a, b)])


def design(body, q):
    """Rows are motors. Columns are gravity XYZ coefficients and springs per term."""
    n = body.n
    R = body.forward(q)[1]
    axes = np.empty((n, 3))
    cols = sum(3 if e[3] == "R" else 2 for e in body.edges)
    X = np.zeros((n, 4, cols))
    blocks = []
    start = 0
    for i, j, m, k, w, v, _, _ in body.edges:
        axes[m] = R[i] @ w
        if k == "R":
            vectors = basis(w)
            displacement = vectors @ (R[j] - R[i]).T
            derivative = np.cross(axes[m], vectors @ R[j].T)
        else:
            derivative = (R[i] @ v)[None]
            displacement = q[m] * derivative
        z = slice(start, start + len(derivative))
        X[m, 1:, z] = 9.81 * derivative.T
        for ancestor in np.flatnonzero(body.desc[:, i]):
            X[ancestor, 1:, z] = 9.81 * np.cross(axes[ancestor], displacement).T
        start = z.stop
        X[m, 0, start] = q[m]
        blocks.append((m, slice(z.start, start + 1)))
        start += 1
    return X, blocks


def fit(body, samples):
    """Exact arithmetic model. No regularization or physical-parameter prior."""
    observations = []
    for q, up, effort in samples:
        X, blocks = design(body, q)
        observations.append((np.einsum("k,ikj->ij", np.r_[1.0, up], X), effort))
    A = np.vstack([p for p, y in observations])
    y = np.hstack([y for p, y in observations])
    theta = np.zeros(A.shape[1])
    smallest = np.inf
    for m, block in reversed(blocks):
        local = A[m :: body.n, block]
        coeff, _, rank, s = np.linalg.lstsq(local, y[m :: body.n], rcond=None)
        if rank < local.shape[1]:
            raise ValueError("unobservable local gravity block")
        theta[block] = coeff
        y -= A[:, block] @ coeff
        smallest = min(smallest, s[-1])
    return theta, float(smallest)


def chart(body, q, theta):
    return (design(body, q)[0] @ theta).T
