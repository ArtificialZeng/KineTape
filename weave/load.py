"""Candidate holder inference with a co-rotating one-dimensional nuisance."""

import numpy as np

from .identify import dd, forward, matvec, record, skew


def design(q, R, h, w, parent):
    X = skew(w)
    S = np.sin(q)[:, :, None, None]
    C = (1 - np.cos(q))[:, :, None, None]
    W = np.eye(3) + S * X + C * (X @ X)
    basis = np.linalg.svd(w[:, None, :])[2][:, 1:, :].transpose(0, 2, 1)
    unit = (S * np.eye(3) + C * X) @ basis
    delta = forward(q, parent, h, w)
    root = np.concatenate((matvec(R, delta)[:, :, None], R - np.eye(3)), axis=2)
    for i in range(len(w)):
        path = []
        j = i
        while j != -1:
            path.insert(0, j)
            j = parent[j]
        T = R.copy()
        cols = [root]
        for j in path:
            cols.append(T @ unit[:, j])
            T = T @ W[:, j]
        yield path, T.swapaxes(1, 2), np.concatenate(cols, axis=2), basis


def solve(raw, model, project=True, bias=None):
    parent, c, h, w = model
    q, R, d = record(raw, bias)
    candidates = []
    for path, T, L, basis in design(q, R, h, w, parent):
        G = dd(T @ L)
        Y = dd(matvec(T, -d))
        M = G.reshape(-1, L.shape[2])
        x = np.linalg.lstsq(M, Y.ravel(), rcond=None)[0]
        if project:
            Z = G.reshape(len(G), -1)
            residual = Y - Z @ np.linalg.lstsq(Z, Y, rcond=1.0e-8)[0]
            U = np.linalg.svd(residual, full_matrices=False)[2]
            for _ in range(6):
                M = (U[1:] @ G).reshape(-1, L.shape[2])
                f = (Y - G @ x) @ U[0]
                F = (f[:, None, None] * np.eye(2)).reshape(-1, 2)
                step = np.linalg.lstsq(
                    np.column_stack((M, F)), (Y @ U[1:].T).ravel(), rcond=None
                )[0]
                x = step[:-2]
                U = np.linalg.svd((U[0] + step[-2:] @ U[1:])[None])[2]
                if np.linalg.norm(step[-2:]) < 1.0e-7:
                    break
        a = x[0]
        p = (x[1:4] - a * c) / (1 - a)
        residual = Y - G @ x
        vals = np.linalg.svd(residual, full_matrices=False)
        err = np.linalg.norm(vals[1][1:] if project else vals[1]) / np.sqrt(len(Y))
        strength = np.linalg.norm(
            M[:, 0] - M[:, 1:] @ np.linalg.lstsq(M[:, 1:], M[:, 0], rcond=None)[0]
        ) / np.sqrt(len(Y))
        b = np.zeros_like(h)
        b[path] = matvec(basis[path], x[4:].reshape(-1, 2)) / (1 - a)
        candidates.append((err, 1 - a, path, p, vals[2][0], strength, b))
    best = min(z[0] for z in candidates)
    selected = min(
        [z for z in candidates if z[0] <= best * 1.18], key=lambda z: len(z[2])
    )
    return selected, candidates
