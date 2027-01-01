"""Read attachment support, scale and capture time from drive residuals."""

import numpy as np
from scipy.optimize import least_squares

from catfall.motion import HZ
from spindle.policy import Wait, ancestry

from .drive import SPAN, delays, fields, reactions


def pathfit(e, F, y):
    # For each candidate path the reaction is a two-dimensional real signal.
    options = []
    for tip, mask in enumerate(
        np.vstack([ancestry(e.parent), np.zeros(len(e.w), bool)])
    ):
        a = -e.d * e.w * mask
        b = e.w * (~mask)
        w = F[:, :1]
        h = F[:, 1:]

        def product(k, f):
            return (f.reshape(-1, 1) * k.conj()).real.ravel()

        if e.alpha or mask.all() or not mask.any():
            alpha = e.alpha or 1.0
            k = a + alpha * b
            A = np.column_stack((product(k, w), product(k, 1j * w), product(k, h @ k)))
            x = np.linalg.lstsq(A, -y.ravel(), rcond=None)[0]
            if x[2] <= 0:
                continue
            err = np.linalg.norm(A @ x + y.ravel())
        else:
            A = np.column_stack(
                (
                    product(a, w),
                    product(a, 1j * w),
                    product(b, w),
                    product(b, 1j * w),
                    product(a, h @ a),
                    product(b, h @ a) + product(a, h @ b),
                    product(b, h @ b),
                    y.ravel(),
                )
            )
            r = np.linalg.qr(A, mode="r")

            def residual(z, r=r):
                x, y, p, u = z
                return r @ np.array([x, y, x * u, y * u, p, p * u, p * u * u, 1])

            fit = least_squares(
                residual,
                [0.0, 0.0, 0.006, 40.0],
                bounds=([-1, -1, 0.00001, 0.1], [1, 1, 1.0, 1e4]),
                x_scale="jac",
            )
            x = fit.x[:3]
            alpha = fit.x[3]
            err = np.linalg.norm(fit.fun)
        options.append(
            (err, tip if tip < len(mask) else -1, mask, x[0] + 1j * x[1], x[2], alpha)
        )
    if not options:
        raise Wait("path")
    return min(options, key=lambda z: z[0])


def onset(x, idx, F, y, k, delta, rho):
    # At capture the added inertial contribution turns on continuously in
    # displacement, with a velocity jump. Include that jump in each candidate.
    low, high = int(4.6 * HZ) - 1, int(6.6 * HZ) - 1
    Q = np.exp(1j * x[:, 0]) * (delta + rho * (x[:, 1:] @ k))
    z = F[:, 0] * delta + rho * (F[:, 1:] @ k)
    pred = (z[:, None] * k.conj()).real
    gain = ((y + pred) ** 2 - y**2).sum(1)
    in_range = (idx >= low) & (idx <= high)
    coarse = idx[in_range][np.cumsum(gain[in_range]).argmax()]
    points = np.arange(max(low, coarse - 60), min(high, coarse + 60) + 1)
    region = np.arange(points[0] - 55, points[-1] + 56)
    R = np.exp(-1j * x[region, 0])
    jump = np.where(region[:, None] > points, Q[region, None] - Q[points], 0.0)
    dd = (
        2 * (jump[6:] + jump[:-6])
        - 27 * (jump[1:-5] + jump[5:-1])
        + 270 * (jump[2:-4] + jump[4:-2])
        - 490 * jump[3:-3]
    ) * (HZ**2 / 180)
    window = np.cos(np.arange(-SPAN, SPAN + 1) * np.pi / (2 * SPAN)) ** 6
    from scipy.signal import fftconvolve

    f = fftconvolve(
        dd * R[3:-3, None], (window / window.sum())[:, None], mode="valid", axes=0
    )
    dif = y[region[SPAN + 3 : -SPAN - 3] - idx[0]]
    # Sum squared error after projection into the two dimensional force plane.
    J = np.stack([k.real, k.imag])
    B = J @ J.T
    d = dif @ J.T
    cost = (
        f.real**2 * B[0, 0]
        + 2 * f.real * f.imag * B[0, 1]
        + f.imag**2 * B[1, 1]
        + 2 * (d[:, :1] * f.real + d[:, 1:] * f.imag)
    ).sum(0)
    return int(points[cost.argmin()])


def contact(e, x, u):
    fr = fields(x, u)
    delay, scales = delays(fr, e.lin, e.z, 4 * HZ)
    idx, F, *_ = fr
    y = reactions(fr, delay, scales, e.lin, e.z)
    last = idx > int(6.6 * HZ) + SPAN + 3
    if last.sum() < 80:
        raise Wait("short")
    err, tip, path, d, r, a = pathfit(e, F[last], y[last])
    k = e.w * np.where(path, -e.d, a)
    t = onset(x, idx, F, y, k, d, r)
    return t, tip, path, d, r, a, delay, err
