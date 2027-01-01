"""Joint identification from the empty, A, A+B and B segments of one run."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import fftconvolve

from beam.learn import integral
from catfall.motion import HZ
from cove.identify import real, sensor_rows
from moor.infer import Law
from sounding.inverse import Map
from sounding.policy import Knowledge
from spindle.policy import Wait, ancestry
from wake.drive import SPAN, fields


def infer_scale(a, b, c):
    """Common coefficient scale in a=d*theta_A, b=d*theta_B, c=d*theta_AB."""
    if not (min(a, b) > 0 and max(a, b) < c < a + b):
        raise Wait("incompatible overlap")
    return (a * b + np.sqrt(a * b * (c - a) * (c - b))) / (a + b - c)


def balance_scale(a, c, pa, pb, pc):
    # The three home points scale together. The barycentric coordinate is invariant.
    if abs(pa - pb) < 0.075 * max(abs(pa), abs(pb)):
        raise Wait("lever")
    r = ((pc - pb) / (pa - pb)).real
    if not 0 < r < a / c < 1:
        raise Wait("moment")
    return a * c * (1 - r) / (a - r * c)


def segment_drives(x, u, delay, ranges):
    t, F, aa, v, err = fields(x, u)
    n = len(delay)
    D = np.stack((aa, v, err[delay, :, np.arange(n)].T), axis=2)
    S = np.column_stack((F[:, 0].real, F[:, 0].imag, F[:, 1:].real, -F[:, 1:].imag))
    # Use broad weak drive equations only under persistent excitation.
    window = np.hanning(51)

    def blur(v):
        return fftconvolve(
            v,
            (window / window.sum()).reshape((-1,) + (1,) * (v.ndim - 1)),
            mode="same",
            axes=0,
        )

    D, S = blur(D), blur(S)
    force = np.max(abs(D[:, :, 0]), axis=1)
    rows = []
    for start, end in ranges:
        ok = (
            (t > start + SPAN + 30)
            & (t < end - SPAN - 30)
            & (t % 6 == 0)
            & (force > 2.0)
        )
        rows.append(
            np.stack(
                [
                    np.linalg.qr(np.column_stack((D[ok, j], S[ok])), mode="r")
                    for j in range(n)
                ]
            )
        )
    # Eliminate a single common drive per edge across all modes.
    drives = np.concatenate([r[:, :, :3] for r in rows], axis=1)
    S = np.zeros((n, drives.shape[1], len(rows) * (2 * n + 2)))
    j = 0
    for i, r in enumerate(rows):
        S[:, j : j + r.shape[1], i * (2 * n + 2) : (i + 1) * (2 * n + 2)] = r[:, :, 3:]
        j += r.shape[1]
    q = np.linalg.qr(drives, mode="reduced")[0]
    return S - q @ (q.transpose(0, 2, 1) @ S)


@dataclass
class Result:
    model: Knowledge
    h: float
    a: float
    b: float
    c: float
    theta_a: float
    delta: complex
    par: np.ndarray
    cost: float
    retained: float | None
    homes: tuple


def fit(
    hist,
    f,
    grasp,
    release,
    blocks=(),
    initial=None,
    sealed=False,
    *,
    same_point=False,
    preload=False,
):
    """All time indices refer to the last sample before a mode change."""
    x = np.vstack([hist.obs, *blocks])
    u = np.vstack([hist.cmds, *hist.moves])
    t, _tip, path, _, _, _, delay, scatter = hist.contact
    e = hist.root
    n = len(e.w)
    tree = ancestry(e.parent)
    codes = np.where(tree, np.arange(n), np.where(tree.T, np.arange(n)[:, None], n))
    i, j = np.triu_indices(n)
    off = i != j
    joint = grasp < release
    ranges = [(0, t), (t, min(grasp, release))]
    if joint:
        ranges.append((grasp, release))
    ranges.append((max(release, grasp), len(x) - 1))
    if preload:
        # A nonempty interval of possible arrival ticks. Exclude its interior.
        ranges[1] = t, preload[0]
        ranges[2] = preload[1], release
    Z = [
        np.linalg.qr(integral(x[start : end + 1])[:, 1:], mode="r")
        for start, end in ranges
    ]
    D = segment_drives(x, u, delay, ranges)
    S = sensor_rows(x[: len(hist.acc) + 2], hist.acc)
    qr = np.linalg.qr(
        np.column_stack((S[:, 0], S[:, -2], S[:, 1 : n + 1], -S[:, -1])), mode="r"
    )
    imu = qr[2:, 2:]
    nominal = (f.low + f.high) / 2
    p, theta = f.point(nominal)
    law = f.model.law
    lin = law.inertia * law.lin - law.added * law.cargo
    locked = f.low != f.high
    k = len(ranges) - 1
    if initial is None:
        initial = np.r_[
            f.w.real,
            f.w.imag,
            f.d,
            lin.real,
            lin.imag,
            nominal,
            np.tile([theta, p.real, p.imag, 0.04], k),
        ]
    lo = np.r_[
        np.full(2 * n, -2.0),
        np.full(n, 0.001),
        np.full(2 * n, -2.0),
        0.001,
        np.tile([0.001, -1.0, -1.0, 0.00001], k),
    ]
    hi = np.r_[
        np.full(2 * n, 2.0),
        np.full(n, 50000.0),
        np.full(2 * n, 2.0),
        0.25,
        np.tile([4.0, 1.0, 1.0, 1.5], k),
    ]

    def decode(par):
        w = par[:n] + 1j * par[n : 2 * n]
        d = par[2 * n : 3 * n]
        l = par[3 * n : 4 * n] + 1j * par[4 * n : 5 * n]
        scale = par[5 * n]
        z = w * np.where(path, -scale * d, 1.0)
        z0 = (w.conj()[:, None] * w) * np.append(d, -1 / scale)[codes]
        U = (z.conj()[:, None] * z) / scale
        modes = [(1.0, l, z0, 0.0, 0j)]
        # Independent coefficients, points and spin inertia. The fit knows
        # neither which modes overlap nor that their masses are additive.
        for m, re, im, J in par[5 * n + 1 :].reshape(-1, 4):
            p = complex(re, im)
            modes.append(
                (
                    1 + J + m * abs(p) ** 2 / scale,
                    l + (m * p.conjugate() / scale) * z,
                    z0 + m * U,
                    m,
                    p,
                )
            )
        return w, d, scale, z, modes

    def cost(par):
        w, _d, scale, _z, modes = decode(par)
        y = [real(imu @ np.r_[w, 1.0]) * hist.weight]
        h = []
        for Y, (lam, l, A, _, _) in zip(Z, modes, strict=True):
            terms = A[i, j]
            y.append(
                (
                    Y
                    @ np.concatenate(
                        ([lam], l.real, l.imag, terms.real, terms.imag[off])
                    )
                )
                * 1500
            )
            h.extend([l.real, l.imag, A.real, A.imag])
        y.append(np.einsum("ijk,ik->ij", D, np.column_stack(h)).ravel() * 3)
        if preload:
            # One intact helper mounted at the same point as the target.
            A, C, B = par[5 * n + 1 :].reshape(3, 4)
            y.extend(
                [(A[1:3] - B[1:3]) * 1e5, (A[1:] + np.r_[0, 0, B[3]] - C[1:]) * 1e5]
            )
        if same_point:
            diff = modes[1][4] - modes[2][4]
            y.append(np.array([diff.real, diff.imag]) * 1.0e5)
        if locked:
            y.append([scale / nominal - 1])
        return np.concatenate(y)

    res = least_squares(
        cost, np.clip(initial, lo, hi), bounds=(lo, hi), x_scale="jac", max_nfev=32
    )
    w, d, scale, z, modes = decode(res.x)
    lam, l, A, b, p = modes[-1]
    a = modes[1][3]
    c = modes[2][3] if joint else None
    if same_point:
        if joint or not locked:
            raise Wait("requires two aligned ambiguous modes")
        laws = []
        for lam, l, A, r, _ in modes[1:]:
            laws.append(
                Law(z / p, l / lam, A / lam, e.lag, None, lam, r * abs(p) ** 2 / scale)
            )
        return laws, a, b, p
    raw_a, raw_b, raw_c = a, b, c
    y = 1.0
    homes = tuple(s[4] for s in modes[1:])
    if locked:
        if not joint:
            raise Wait("missing overlap")
        pa, pc, pb = homes
        factor = infer_scale(a, b, c) if sealed else balance_scale(a, c, pa, pb, pc)
        # All strokes towards the socket either stay fixed or rescale with x.
        y = factor if path.all() else 1.0
        scale *= y * y / factor
        z = z * y
        p = p * y
        a, b, c = a / factor, b / factor, c / factor
    if abs(p) < 0.005 or b < 0.05 or b > 0.7:
        raise Wait("mass")
    h = 1 / b - 1
    body = f.model.body
    center = -np.linalg.solve(qr[:2, :2], qr[:2, 2:] @ np.r_[w, 1.0])[0]
    law = Law(z / p, l / lam, A / lam, e.lag, None, lam, b * abs(p) ** 2 / scale)
    score = b * np.where(path, d * scale, 1 / (d * scale))
    new = Map(
        body.parent, score, body.site, b * p, center - b * p, w - b * z, h, scatter
    )
    at = x[grasp - 39 : grasp + 1].mean(0)
    change = 0j
    if joint:
        # The combined center is fixed until A detaches. Keep the displacement
        # already delivered during that interval when changing to the B frame.
        end = x[release - 39 : release + 1].mean(0)
        pc = y * modes[2][4]

        def shift(state):
            return np.exp(1j * state[0]) * (
                b * (p + z @ state[1:]) - c * (pc + z @ state[1:])
            )

        change = shift(end) - shift(at)
        M = np.vstack((z.real, z.imag))
        goal = -change * np.exp(-1j * at[0]) / (1 - b)
        at[1:] += np.linalg.pinv(M) @ np.array([goal.real, goal.imag])
    model = Knowledge(law, new, at, x[-1], len(x) / HZ)
    retained = None
    if joint:
        retained = (b / (1 - b)) / (c / (1 - c) - a / (1 - a))
    return Result(
        model,
        h,
        raw_a,
        raw_b,
        raw_c,
        a,
        change,
        res.x,
        float(res.cost),
        retained,
        homes,
    )
