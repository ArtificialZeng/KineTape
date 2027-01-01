"""Recover signed spatial hinge lines from a pivot and a free motion."""

import numpy as np
from scipy.spatial.transform import Rotation

from weave.identify import dd, matvec, record, skew


def motion(model, q, R):
    parent, c, h, w = model
    order = []

    def visit(j):
        order.append(j)
        for child in np.flatnonzero(parent == j):
            visit(int(child))

    visit(-1)
    # Use column n for the base (also indexed with -1).
    Q = np.empty((len(q), len(parent) + 1, 3, 3))
    Q[:, -1] = R
    for j in order[1:]:
        Q[:, j] = (
            Q[:, parent[j]] @ Rotation.from_rotvec(q[:, j, None] * w[j]).as_matrix()
        )
    t = np.vstack((-np.cross(w, h), c))
    ell = t.copy()
    np.subtract.at(ell, parent, t[:-1])
    return Q, ell, order


def eq(model, raw, pinned):
    parent, _c, _h, _w = model
    q, R, d = record(raw)
    p = (
        np.linalg.lstsq(dd(np.eye(3) - R).reshape(-1, 3), dd(d).ravel(), rcond=None)[0]
        if pinned
        else np.zeros(3)
    )
    Q, ell, order = motion(model, q, R)
    W = (Q[:-4] - 8 * Q[1:-3] + 8 * Q[3:-1] - Q[4:]) / 0.024
    B = Q[2:-2]
    omega = B.swapaxes(-1, -2) @ W
    omega = 0.5 * (omega - omega.swapaxes(-1, -2))
    om = omega[:, :, [2, 0, 1], [1, 2, 0]]
    E = (
        np.eye(3)[np.triu_indices(3)[0]][:, :, None]
        * np.eye(3)[np.triu_indices(3)[1]][:, None, :]
    )
    E = 0.5 * (E + E.swapaxes(1, 2))
    spin = B @ np.einsum("kij,tnj->tnik", E, om)
    A = spin.transpose(0, 2, 1, 3).reshape(len(spin), 3, -1)
    X = matvec(B, ell)
    V = matvec(W, ell)
    for j in order[:0:-1]:
        X[:, parent[j]] += X[:, j]
        V[:, parent[j]] += V[:, j]
    D, U = X[:, -1], V[:, -1]
    b = np.cross(D, U)
    if pinned:
        b -= np.cross(D - B[:, -1] @ p, U - W[:, -1] @ p)
    O = skew(X[:, :-1]) @ (W[:, parent] - W[:, :-1]) - skew(V[:, :-1]) @ (
        B[:, parent] - B[:, :-1]
    )
    O = O.transpose(0, 2, 1, 3).reshape(len(B), 3, -1)

    def avg(Z):
        n = len(Z) // 10
        return Z[: 10 * n].reshape(n, 10, *Z.shape[1:]).mean(axis=1).reshape(n * 3, -1)

    return avg(A), avg(O), avg(b), p


def fit_lines(model, free, dock):
    _parent, _c, _h, _w = model
    sets = [eq(model, free, False)]
    if dock is not None:
        sets.append(eq(model, dock, True))
    A, O, b = [np.vstack(z) for z in zip(*(s[:3] for s in sets))]
    B = np.column_stack((O, b))
    B = B - A @ np.linalg.lstsq(A, B, rcond=1.0e-5)[0]
    O, b = B[:, :-1], B[:, -1]
    offset, _, rank, s = np.linalg.lstsq(O, b, rcond=1.0e-4)
    return offset.reshape(-1, 3), sets[-1][-1], np.std(b - O @ offset), rank, s


def load(model, geometry, raw, bias):
    parent, c, h, w = model
    offsets = geometry[0]
    q, R, d = record(raw, bias)
    Q, ell, order = motion(model, q, R)
    body = matvec(Q, ell).sum(1) - c
    anchors = np.zeros_like(Q[:, :, :, 0])
    for j in order[1:]:
        anchors[:, j] = anchors[:, parent[j]] + (Q[:, parent[j]] - Q[:, j]) @ offsets[j]
    candidates = []
    for j in range(len(parent)):
        T = Q[:, j].swapaxes(1, 2)
        L = np.concatenate(
            ((anchors[:, j] - body)[:, :, None], Q[:, j] - np.eye(3)), axis=2
        )
        G = dd(T @ L)
        Y = dd(matvec(T, -d - body))
        Z = G.reshape(len(G), -1)
        residual = Y - Z @ np.linalg.lstsq(Z, Y, rcond=1.0e-8)[0]
        U = np.linalg.svd(residual, full_matrices=False)[2]
        x = np.linalg.lstsq(G.reshape(-1, 4), Y.ravel(), rcond=None)[0]
        for _ in range(6):
            M = (U[1:] @ G).reshape(-1, 4)
            F = (((Y - G @ x) @ U[0])[:, None, None] * np.eye(2)).reshape(-1, 2)
            step = np.linalg.lstsq(
                np.column_stack((M, F)), (Y @ U[1:].T).ravel(), rcond=None
            )[0]
            x = step[:-2]
            U = np.linalg.svd((U[0] + step[-2:] @ U[1:])[None])[2]
            if np.linalg.norm(step[-2:]) < 1.0e-7:
                break
        err = np.std((Y - G @ x) @ U[1:].T)
        strength = np.std(
            M[:, 0] - M[:, 1:] @ np.linalg.lstsq(M[:, 1:], M[:, 0], rcond=None)[0]
        )
        path = []
        while j != -1:
            path.insert(0, int(j))
            j = parent[j]
        p = x[1:] / x[0]
        b = np.zeros_like(h)
        b[path] = np.cross(w[path], p - offsets[path])
        candidates.append((err, x[0], path, p, U[0], strength, b))
    return min(candidates, key=lambda a: a[0]), candidates
