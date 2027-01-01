"""Joint inversion of linear and angular momentum. See THEORY.md for units."""

import numpy as np
from scipy.linalg import solve as direct

from pivot.geometry import eq, motion
from skate.identify import axis, velocity
from skate.policy import spin
from weave.identify import matvec, record, skew


def avg(Z):
    n = len(Z) // 10
    return Z[: 10 * n].reshape(n, 10, *Z.shape[1:]).mean(1).reshape(3 * n, -1)


def demean(Z):
    z = Z.reshape(-1, 3, Z.shape[1])
    return (z - z.mean(0)).reshape(Z.shape)


def prep(rec, free, pin):
    model, bias, _ = rec
    p, _, H, n = axis(model, pin, bias)
    omega = spin(pin[1])
    c = model[1]
    vb = n * (n @ np.cross(omega, c - p)) - np.cross(omega, c)
    A, O, b, _ = eq(model, free, False)
    X = np.column_stack((A, O, -b))
    A, O, b, _ = eq(model, pin, False)
    G = demean(np.column_stack((A, O, -b - avg(H))))
    return np.vstack((X, G)), vb, omega


def solve(rec, cal, raw, ends=()):
    model, bias, _ = rec
    X, vb, omega = cal
    P, c, _h, _w = model
    q, R, d = record(raw, bias)
    Q, ell, _ = motion(model, q, R)
    Y = -d - matvec(Q, ell).sum(1) + c
    t = 0.002 * np.arange(len(q))[:, None]
    V = velocity(Y)
    Z = t[2:-2] * V - Y[2:-2]
    F = avg(-skew(V) - skew(Z) @ skew(omega))
    rhs = avg(-np.cross(Y[2:-2], V) + np.cross(Z, np.cross(omega, c)))
    A, O, b, _ = eq(model, raw, False)
    # One common set of empty-body parameters for all three segments.
    # The holder changes only the six central spin columns.
    data = []
    for i in range(len(P)):
        S = A[:, 6 * i : 6 * i + 6]
        B = demean(np.column_stack((A, O, -b, F, S, rhs)))
        L = np.vstack((np.pad(X, ((0, 0), (0, 10))), B))
        U, r = L[:, :-1], L[:, -1]
        z, _, _rank, _s = np.linalg.lstsq(U, r, rcond=1.0e-5)
        theta = z[-10]
        a = z[-9:-6]
        beta = np.cross(omega, c + a)
        y = t * (vb + beta / theta) + (1 - theta) / theta * Y
        data.append((np.std(U @ z - r), i, theta, c + a / theta, y, z))
    e, i, theta, _p, y, z = min(data)
    k = len(z)
    B = demean(np.column_stack((A, O, -b, F, A[:, 6 * i : 6 * i + 6], rhs)))
    L = np.vstack((np.pad(X, ((0, 0), (0, 10))), B))
    U, r = L[:, :-1], L[:, -1]
    raw_y = y
    raw_theta = theta
    # Integrals H, G of a piecewise-constant acceleration correction.
    resolution = 0.06
    u = np.maximum(t - np.arange(0, t[-1, 0], resolution), 0)
    H = np.minimum(u, resolution)
    G = (u - H / 2) * H
    a = z[-9:-6]
    correction = np.zeros((G.shape[1], 3))
    for _ in range(2):
        beta = np.cross(omega, c + a)
        xx = Y + a + t * beta + G @ correction
        vv = V + beta + H[2:-2] @ correction

        def blk(x):
            return x[: 10 * (len(x) // 10)].reshape(-1, 10, *x.shape[1:]).mean(1)

        def design(x, W):
            return (
                blk(skew(x))[:, :, None, :] * blk(W[2:-2])[:, None, :, None]
            ).reshape(len(B), -1)

        J = demean(design(xx[2:-2], H) - design(vv, G))
        M = U.copy()
        idx = slice(-len(B), None)
        M[idx, -9:-6] += demean(
            avg(
                -skew(H[2:-2] @ correction)
                - skew((t * H - G)[2:-2] @ correction) @ skew(omega)
            )
        )
        rhs2 = r.copy()
        rhs2[idx] += (M[idx, :] - U[idx, :]) @ z + demean(
            avg(np.cross((G @ correction)[2:-2], (H @ correction)[2:-2]))
        )[:, 0]
        # Normal equations with the large zero block above J left implicit.
        mat = np.block([[M.T @ M, M[idx].T @ J], [J.T @ M[idx], J.T @ J]])
        mat.flat[:: len(mat) + 1] += np.r_[
            np.full(k, 1e-10), np.full(J.shape[1], (0.00065) ** 2)
        ]
        right = np.r_[M.T @ rhs2, J.T @ rhs2[idx]]
        if ends:
            for end in ends:
                w1 = spin(raw[1][:end])
                T = skew(R[end - 1] @ w1)
                # soft relative-velocity observation on short, quiet plateaus
                window = slice(end - 31, end)
                weights = np.linspace(-1, 1, 31)
                weights = weights / (0.03 * (weights @ weights))
                v = weights @ Y[window]
                time = t[end - 16, 0]
                D = np.zeros((3, len(mat)))
                D[:, k - 9 : k - 6] = (np.eye(3) - time * T) @ skew(omega) - T
                D[:, k:] = np.kron(H[end - 16], np.eye(3)) - np.kron(G[end - 16], T)
                rhs0 = T @ Y[end - 16] - v - D[:, k - 9 : k - 6] @ c - T @ c
                lam = 0.004
                mat += lam**2 * D.T @ D
                right += lam**2 * D.T @ rhs0
        est = direct(mat, right, assume_a="pos")
        z = est[:k]
        correction = est[k:].reshape(-1, 3)
        theta = z[-10]
        a = z[-9:-6]
    beta = np.cross(omega, c + a)
    y = t * (vb + beta / theta) + (1 - theta) / theta * (Y + G @ correction)
    # A local sensitivity proxy, conditional on the selected body and holder.
    gradient = np.zeros((3, len(mat)))
    gradient[:, k - 10] = -(Y[-1] + G[-1] @ correction + t[-1] * beta) / theta**2
    gradient[:, k - 9 : k - 6] = t[-1] * skew(omega) / theta
    gradient[:, k:] = (1 - theta) / theta * np.kron(G[-1], np.eye(3))
    sigma = 7.0e-7 * np.sqrt(
        np.trace(gradient @ direct(mat, gradient.T, assume_a="pos"))
    )
    return (e, i, theta, c + a / theta, y, z), {
        "sensitivity": sigma,
        "linear": raw_y,
        "initial_theta": raw_theta,
        "ratio": sorted(row[0] for row in data)[1] / max(e, 1.0e-14),
    }
