"""Local inverse dynamics and the part of a hidden tree seen by one task."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from bough.stroke import close
from sweep.weak import difference


def metric(q, u):
    """One symmetric effective inertia per 80 ms from synchronous q and u."""
    if len(q) != len(u) + 1 or len(u) % 160:
        raise ValueError("incomplete records")
    n = q.shape[1]
    z, v, a = difference(q)
    fits, errors, poses = [], [], []
    for i in range(0, len(u), 160):
        sl = slice(i, i + 159)
        t = np.linspace(-1, 1, 159)[:, None]

        def smooth(f):
            return gaussian_filter1d(f, 1.7, axis=0)[5:-5:2]

        A = smooth(
            np.column_stack([a[sl], a[sl] * t, v[sl], t, t * t, t**3, np.ones_like(t)])
        )
        Y = smooth(u[1:][sl])
        inv = np.linalg.pinv(A)
        m = inv @ Y
        scales = np.linalg.norm(inv[:n], axis=1)[:, None] * np.std(A @ m - Y, axis=0)
        errors.append(np.maximum(scales, 1.0e-10))
        fits.append(m[:n])
        poses.append(np.mean(z[sl], axis=0))
    weights = np.array(errors) ** -2
    num = weights * np.array(fits)
    den = weights + weights.transpose(0, 2, 1)
    return np.array(poses), (num + num.transpose(0, 2, 1)) / den, den**-0.5


def links(m, e):
    """Empirical evidence, not independent-sample z scores."""
    local = np.median(abs(m) / e, axis=0)
    pooled = (
        np.sqrt(len(m))
        * abs(np.mean(m, axis=0))
        / np.maximum(np.std(m, axis=0), 1.0e-10)
    )
    return np.maximum(local / 3.2, pooled / 4.8)


def quotient(score, order):
    """Contract connected components outside the task path, then fill prefixes."""
    n = len(score)
    off = np.setdiff1d(np.arange(n), order)
    hits = score > 1.0
    ix = np.ix_(off, off)
    peers = hits[ix] | np.eye(len(off), dtype=bool)
    raw = (hits[np.ix_(off, order)] * np.arange(1, len(order) + 1)).max(axis=1)
    depth = np.max(close(peers) * raw, axis=1, initial=0)
    return off, depth


def graph(x, m, e, order):
    score = links(m, e)
    off, d = quotient(score, order)
    versions = [d]
    for j in range(2):
        versions.append(quotient(links(m[j::2], e[j::2]), order)[1])
    versions = np.asarray(versions)
    # A job must be admissible for every estimated attachment.
    depth = versions.max(axis=0)
    n = len(score)
    S = (score > 1.0) | np.eye(n, dtype=bool)
    S[np.ix_(order, order)] = True
    S[np.ix_(off, order)] = depth[:, None] > np.arange(len(order))
    S[np.ix_(order, off)] = S[np.ix_(off, order)].T
    # Only equal off-path neighborhoods need an orientation tie-breaker.
    A = np.column_stack([x, np.ones(len(x))])
    delta = np.linalg.lstsq(A, m.reshape(len(m), -1), rcond=None)[0][:-1].reshape(
        (n,) * 3
    )
    grad = np.hypot(np.einsum("jii->ij", delta), np.einsum("jij->ij", delta))
    D = np.zeros_like(S)
    D[np.ix_(order, off)] = S[np.ix_(order, off)]
    for i in off:
        for j in off:
            if S[i, j] and np.array_equal(S[i], S[j]) and grad[i, j] > grad[j, i]:
                D[i, j] = True
    return D, S, versions, score, grad
