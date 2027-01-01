"""The infinitesimal opening direction from a load change, with no pose model."""

import numpy as np


def signal(g, d, h, k):
    eig, U = np.linalg.eigh(g)
    if len(g) < 6 or eig[-5] <= 0.0:
        raise ValueError("insufficient span")
    base = U[:, -5:]
    c = base @ ((base.T @ h) / eig[-5:])
    null = U[:, :-5]
    return null.T @ (k - np.einsum("i,ijk->jk", c, d)), null, c, eig


def local(A, B, o):
    ix = np.ix_(o, o)
    return (
        (B.mass - A.mass)[ix],
        (B.derivative - A.derivative)[np.ix_(o, o, o)],
        (B.static - A.static)[o] / 9.81,
        ((B.stiffness - A.stiffness) / 9.81)[ix],
    )


def steer(g, d, h, k, height, random=None, span=0.22):
    e, v, c, eig = signal(g, d, h, k)
    if np.linalg.norm(h) < 1e-9:
        raise ValueError("no vertical signal")
    z = h / np.linalg.norm(h)
    P = np.eye(len(g)) - np.outer(z, z)
    axis = np.linalg.svd(e @ P, full_matrices=False)[2][0]
    amount = np.clip(height * (h @ c) / np.linalg.norm(h), -0.8 * span, 0.8 * span)
    mid = amount * z

    def move(w, flip=True):
        w = P @ w
        if np.linalg.norm(w) < 1.0e-12:
            w = P[:, np.argmax(np.diag(P))]
        w = w / np.linalg.norm(w)
        if flip and (e @ w) @ (e @ mid) < 0:
            w = -w
        # Correct the common lift request to second order at fixed travel.
        b = amount
        for _ in range(3):
            q = b * z + np.sqrt(span**2 - b**2) * w
            b = np.clip(
                (height * (h @ c) - 0.5 * q @ k @ q) / np.linalg.norm(h),
                -0.8 * span,
                0.8 * span,
            )
        return b * z + np.sqrt(span**2 - b**2) * w

    plans = {"open": move(axis)}
    if random is not None:
        _, U = np.linalg.eigh(g)
        base = U[:, -5:]
        volume = np.einsum("ij,ijk->k", (base / eig[-5:]) @ base.T, d)
        plans.update(
            random=move(random, False), null=move(v[:, 0]), volume=move(volume)
        )
    return plans, e, eig
