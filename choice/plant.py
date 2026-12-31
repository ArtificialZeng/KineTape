"""After initialization the servo uses no spring matrix, plate state or contact loads."""

import copy

import mujoco as mj
import numpy as np

from carried.trial import D, H, M, Meter, change, reduce_window, smooth, split
from relay.experiment import DT, build
from transfer.trial import DZ, HALF, LEG, SHIFT, WIDTH


def colors(L):
    return np.indices((L, L)).sum(axis=0).ravel() % 2 == 1


def servo(d, integ, x, v, y, p, frozen=None):
    n = len(y)
    nv = (y - x) / DT
    e = x - d.qpos[:n]
    if frozen is None:
        integ += (DT * 1.26e6) * e
    u = (
        200 * x
        + p
        + M * (nv - v) / DT
        + D * nv
        + 28000 * e
        + 34 * (v - d.qvel[:n])
        + integ
    )
    if frozen is not None:
        active, slope = frozen
        u[active] += (slope[active] - 200) * (x[active] - H)
    return u, nv


def exchange(seed, L, world):
    _, m, old, _, meta = build(seed, L)
    n = L * L
    b = colors(L)
    d = mj.MjData(m)
    x = H * (~b)
    v = np.zeros(n)
    integ = old @ x - 200 * x
    d.qpos[:n] = x
    d.qpos[n + 2] = 0.021 + H - 2e-6
    meter = Meter(n)
    base = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    rng = np.random.default_rng(10 * seed + world)
    truth = change(m, old, rng)
    final = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    pos = [x]
    signals, ids = [], []
    for j, moving in enumerate([b, ~b]):
        p = split(meta, ~moving)
        for t in range(1, HALF + 1):
            if not j and t <= SHIFT:
                a = smooth(t / SHIFT)
                m.jnt_stiffness[:n] = (1 - a) * base[0] + a * final[0]
                m.tendon_stiffness[:] = (1 - a) * base[1] + a * final[1]
            fraction = smooth(smooth(t / HALF if j == 0 else 1 - t / HALF))
            y = H * np.where(moving, fraction, 1.0)
            u, v = servo(d, integ, x, v, y, p)
            meter.step(m, d, u)
            x = y
            pos.append(d.qpos[:n].copy())
            u[~moving] = np.nan
            signals.append(u)
            ids.append(meter.ids)
    pos = np.array(pos)
    noisy = pos + rng.uniform(-2e-6, 2e-6, pos.shape)
    sample = []
    event = 0
    for k in [160, 448]:
        xp, yp = np.empty(n), np.empty(n)
        for moving, start in [(b, k), (~b, 2 * HALF - k - WIDTH)]:
            who = set(np.flatnonzero(moving))
            event += sum(len(i & who) for i in ids[start : start + WIDTH])
            X, Y = reduce_window(
                noisy[start - 1 : start + WIDTH + 1],
                np.array(signals[start : start + WIDTH]),
            )
            xp[moving] = X[moving]
            yp[moving] = Y[moving] + rng.uniform(-0.010, 0.010, moving.sum()) / H
        sample.append((xp, yp))
    (xa, ya), (xb, yb) = sample
    est = (yb - ya) / (xb - xa)
    metrics = meter.metrics()
    metrics.update(
        contaminated=event,
        matched=meter.ids == set(np.flatnonzero(b)),
        min_span=float((xb - xa).min()),
    )
    return (m, d, integ), meta, old, truth.diagonal(), est, metrics, np.asarray(sample)


def deliver(state, meta, load, slope=None, *, incoming=None):
    m, source, mem = state
    d = copy.copy(source)
    integ = mem.copy()
    b = colors(meta["L"]) if incoming is None else incoming
    x = H * b
    v = np.zeros(len(x))
    p = split(meta, b)
    z = H
    vz = 0.0
    drive = load > 0
    meet = H * (b | drive)
    meter = Meter(len(x))
    match = []
    for k, (target, q, h) in enumerate(
        [
            (meet, p, H),
            (meet, load, H),
            (H * drive, load, H),
            ((H + DZ) * drive, load, H + DZ),
            ((H + DZ) * drive, load, H + DZ),
        ]
    ):
        origin = x
        start = z
        frozen = (drive, slope) if k >= 3 and slope is not None else None
        for j in range(1, LEG + 1):
            a = smooth(j / LEG)
            y = origin + a * (target - origin)
            zz = start + a * (h - start)
            nz = (zz - z) / DT
            pressure = (p + a * (q - p)) * (1 + (nz - vz) / DT / 9.81)
            u, v = servo(d, integ, x, v, y, pressure, frozen)
            meter.step(m, d, u)
            meter.rows[-1][1] -= 1000 * (zz - H)
            x, z, vz = y, zz, nz
        p = q
        if k >= 2:
            match.append(meter.ids == set(np.flatnonzero(drive)))
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise RuntimeError("MuJoCo warning")
    result = meter.metrics()
    result.update(matches=match, held_N=float(np.mean(np.asarray(meter.rows)[-50:, 4])))
    return result
