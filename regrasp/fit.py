"""Infer the receiving link and mass fraction, then fit all three modes together."""

from dataclasses import replace

import numpy as np
from scipy.optimize import least_squares

from beam.learn import integral
from catfall.motion import HZ
from cove.identify import real, reroot, sensor_rows
from cove.paths import inverse
from moor.infer import Law
from overlap.fit import segment_drives
from sounding.policy import Knowledge
from spindle.policy import Wait, ancestry
from wake.drive import SPAN, delays, fields, reactions


def contrast(z, l, z2, l2, q):
    """Ratio of added momentum gradients, evaluated at the handover pose."""
    return (l2 + q @ z2) / (l + q @ z)


def locate(hist, f, t):
    # No access to a latch indicator. Include the first gripper as a null model.
    law = f.model.law
    A = law.added
    b = law.cargo
    L = law.lin * law.inertia - A * b
    Z = law.z * law.inertia - A * np.outer(b.conj(), b)
    rows = fields(hist.obs, hist.cmds)
    idx, F, *_ = rows
    delay, coeff = delays(rows, L, Z, 4 * HZ)
    active = idx > t + SPAN + 4
    y = reactions(rows, delay, coeff, L, Z)[active] / A
    F = F[active]
    q = hist.obs[t, 1:]
    W = F[:, 0] * (1 + q @ b)
    H = F[:, 1:] - F[:, :1] * q
    options = []
    for j, path in enumerate(
        np.vstack((np.zeros(len(b), bool), ancestry(f.model.body.parent)))
    ):
        # In first-grip units the new slopes are b0 + theta*b1.
        b0 = b * (~path)
        b1 = -b * path / f.model.body.score
        u = W + H @ b0
        v = H @ b1
        c0 = y + np.outer(u, b0.conj()).real
        c1 = (np.outer(v, b0.conj()) + np.outer(u, b1.conj())).real
        c2 = np.outer(v, b1.conj()).real
        C = np.stack([a.ravel() for a in (c0, c1, c2)])
        G = C @ C.T
        poly = [2 * G[2, 2], 3 * G[1, 2], G[1, 1] + 2 * G[0, 2], G[0, 1]]
        roots = [1 / 7.5, 1 / 2.4] + [
            float(x.real)
            for x in np.roots(poly)
            if abs(x.imag) < 1e-8 and 1 / 7.5 < x.real < 1 / 2.4
        ]
        for theta in roots:
            m = np.array([1.0, theta, theta**2])
            options.append((float(m @ G @ m), j - 1, theta))
    err, site, theta = min(options)
    runner = min(a for a, i, _ in options if i != site)
    return site, theta, err / max(runner, 1e-20)


def fit(hist, f, t, site, theta0, blocks=(), init=None):
    obs = np.vstack([hist.obs, *blocks])
    cmd = np.vstack([hist.cmds, *hist.moves])
    event, _, mask, *_, delay, _scatter = hist.contact
    rooted = f.model.body
    new = mask ^ ancestry(rooted.parent)[site]
    q = obs[t, 1:]
    parent, package = reroot(rooted.parent, site)
    n = len(mask)
    tree = ancestry(hist.root.parent)
    codes = np.where(tree, np.arange(n), np.where(tree.T, np.arange(n)[:, None], n))
    ranges = [(0, event), (event, t), (t, len(obs) - 1)]
    yaw = [np.linalg.qr(integral(obs[a : b + 1])[:, 1:], mode="r") for a, b in ranges]
    D = segment_drives(obs, cmd, delay, ranges)
    S = sensor_rows(obs[: len(hist.acc) + 2], hist.acc)
    qr = np.linalg.qr(
        np.column_stack((S[:, 0], S[:, -2], S[:, 1 : n + 1], -S[:, -1])), mode="r"
    )
    imu = qr[2:, 2:]
    i, j = np.triu_indices(n)
    off = i != j
    if init is None:
        x = f.low
        first = f.point(x)[1]
        if f.low != f.high:
            x *= first / theta0 if mask.all() else theta0 / first
        p = f.point(x)[0]
        law = f.model.law
        L = law.inertia * law.lin - law.added * law.cargo
        J = law.inertia - 1 - law.added
        init = np.r_[
            f.w.real, f.w.imag, f.d, L.real, L.imag, x, theta0, p.real, p.imag, J
        ]
    lower = np.r_[
        np.full(2 * n, -2.0),
        np.full(n, 0.001),
        np.full(2 * n, -2.0),
        0.001,
        0.06,
        -0.8,
        -0.8,
        1e-6,
    ]
    upper = np.r_[
        np.full(2 * n, 2.0),
        np.full(n, 5.0e4),
        np.full(2 * n, 2.0),
        0.25,
        0.65,
        0.8,
        0.8,
        1.0,
    ]

    def decode(a):
        w = a[:n] + 1j * a[n : 2 * n]
        d = a[2 * n : 3 * n]
        L = a[3 * n : 4 * n] + 1j * a[4 * n : 5 * n]
        x, theta, re, im, J = a[-5:]
        p = complex(re, im)
        Z = np.outer(w.conj(), w) * np.append(d, -1 / x)[codes]
        z = w * np.where(mask, -x * d, 1.0)
        z2 = w * np.where(new, -x * d, 1.0)
        p2 = p + (z - z2) @ q
        rate = theta / x
        modes = [(1.0, L, Z)]
        for h, v in [(p, z), (p2, z2)]:
            modes.append(
                (
                    1 + J + rate * abs(h) ** 2,
                    L + rate * h.conjugate() * v,
                    Z + rate * np.outer(v.conj(), v),
                )
            )
        return modes, w, d, x, theta, p, z, p2, z2

    def residual(a):
        modes, w, *_ = decode(a)
        parts = [real(imu @ np.r_[w, 1.0]) * hist.weight]
        columns = []
        for Y, (I, L, Z) in zip(yaw, modes, strict=True):
            z = Z[i, j]
            parts.append(
                Y @ np.concatenate(([I], L.real, L.imag, z.real, z.imag[off])) * 1500
            )
            columns.extend([L.real, L.imag, Z.real, Z.imag])
        parts.append(np.einsum("ijk,ik->ij", D, np.column_stack(columns)).ravel() * 3)
        return np.concatenate(parts)

    sol = least_squares(
        residual,
        np.clip(init, lower, upper),
        bounds=(lower, upper),
        x_scale="jac",
        max_nfev=22,
    )
    modes, w, d, x, theta, p, z, p2, z2 = decode(sol.x)
    if not 0.10 < theta < 0.48 or abs(p2) < 0.005:
        raise Wait("mass")
    I, L, Z = modes[-1]
    law = Law(z2 / p2, L / I, Z / I, hist.root.lag, None, I, theta * abs(p2) ** 2 / x)
    h = 1 / theta - 1
    c = -np.linalg.solve(qr[:2, :2], qr[:2, 2:] @ np.r_[w, 1.0])[0]

    def score(path):
        return theta * np.where(path, d * x, 1 / (d * x))

    body = replace(
        rooted,
        parent=parent,
        site=package,
        score=score(new),
        delta=theta * p2,
        center=c - theta * p2,
        slopes=w - theta * z2,
        h=h,
    )
    # Re-express the original target pose in the new kinematic coordinates.
    origin = obs[event].copy()
    s = (p + z @ origin[1:]) / p2 - 1
    origin[1:] = inverse(law.cargo) @ np.array([s.real, s.imag])
    k = Knowledge(law, body, origin, obs[-1], len(obs) / HZ)
    first = replace(rooted, score=score(mask), delta=theta * p, h=h)
    return k, h, sol.x, (first.physical(z / p, h), p)
