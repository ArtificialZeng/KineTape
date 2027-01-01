"""Find first-order insensitive pulses with zero total angle per actuator."""

import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve
from scipy.spatial.transform import Rotation

from .words import AXES, subsets, task


def generate(count, length, seed, scale):
    n = 6
    sets = [S for S in subsets(n) if len(S) >= (5 if count == 7 else 2)]
    masks = np.array([np.isin(np.arange(n), S) for S in sets])
    target = next(iter(task("turn").values()))
    rng = np.random.default_rng(seed)
    j = np.hstack([rng.permutation(n) for _ in range(length)])
    A = np.eye(n)[j]
    w = AXES[j]

    def zero(x):
        return x - (A.T @ x / length)[j]

    x = zero(rng.normal(size=len(j)) * scale)
    return masks, target, j, A, w, zero, x


def residual(data, x, der=True, weight=0.26):
    masks, target, j, A, w, _zero, _ = data
    M = masks[:, j]
    _K, L = M.shape
    R = Rotation.from_rotvec(w * x[:, None]).as_matrix()
    B = np.where(M[:, :, None, None], R[None], np.eye(3))
    step = 1
    while step < L:
        B[:, 2 * step - 1 :: 2 * step] = (
            B[:, step - 1 : L - step : 2 * step] @ B[:, 2 * step - 1 :: 2 * step]
        )
        step *= 2
    step //= 2
    while step > 0:
        B[:, 3 * step - 1 :: 2 * step] = (
            B[:, 2 * step - 1 : L - step : 2 * step] @ B[:, 3 * step - 1 :: 2 * step]
        )
        step //= 2
    error = Rotation.from_matrix(B[:, -1] @ target.T).as_rotvec()
    D = (B @ w[None, :, :, None])[..., 0] * M[..., None]
    tail = np.cumsum(
        (D * x[None, :, None])[:, ::-1, None] * A[None, ::-1, :, None], axis=1
    )[:, ::-1]
    out = tail[:, 0][masks]
    r = np.r_[error.ravel(), weight * out.ravel()]
    if not der:
        return r
    # A prior pulse rotates every later derivative axis.
    S = D[:, :, None, :] * A[None, :, :, None] + np.cross(D[:, :, None, :], tail)
    J = np.vstack(
        (
            D.transpose(0, 2, 1).reshape(-1, L),
            weight * S.transpose(0, 2, 3, 1)[masks].reshape(-1, L),
        )
    )
    return r, J - (J @ A / (L // 6))[:, j]


def search(data, it=60, weight=0.25, display=False):
    x = data[-1].copy()
    lam = 0.004
    for k in range(it):
        r, J = residual(data, x, weight=weight)
        if display:
            print(
                k,
                np.round(
                    [np.linalg.norm(r), np.linalg.norm(x), np.max(abs(x)), lam], 7
                ),
                flush=True,
            )
        if np.linalg.norm(r) < 1.0e-9:
            break
        for a in range(8):
            D = J @ J.T
            D.flat[:: len(D) + 1] += lam**2
            step = J.T @ solve(D, -r, assume_a="pos")
            y = data[-2](x + step)
            f = residual(data, y, False, weight=weight)
            ratio = (np.linalg.norm(r) - np.linalg.norm(f)) / max(
                1.0e-12, np.linalg.norm(r) - np.linalg.norm(r + J @ step)
            )
            if ratio > 0.025:
                x = y
                lam = max(
                    1.0e-6,
                    lam * (0.55 if ratio > 0.75 else (1.3 if ratio < 0.23 else 0.91)),
                )
                break
            lam *= 3
        else:
            break
    return x


def quantize(ports, angles):
    # Integral picoradians. Keep exact zero sums even after rounding.
    ints = np.rint(angles * 10**12).astype(np.int64)
    for j in range(6):
        i = np.flatnonzero(ports == j)
        ints[i[-1]] -= ints[i].sum()
    return np.column_stack((ports, ints)).tolist()


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument(
        "output", type=Path, help="New candidate file. Certify it separately."
    )
    filename = p.parse_args().output
    obj = {}
    for args in ((7, 26, 24, 0.31), (57, 142, 2006, 0.24)):
        data = generate(*args)
        x = search(data, it=110)
        obj[str(args[0])] = quantize(data[2], x)
    with filename.open("x") as f:
        json.dump(obj, f, indent=1)
