"""The identification pass is an actual A-to-B transfer, without extra poses."""

import copy
import itertools

import mujoco as mj
import numpy as np

from carried.trial import D, H, M, Meter, change, reduce_window, smooth, split
from relay.experiment import DT, build

from .motion import fit, reference, roles

HALF = 640
SHIFT = 40
WIDTH = 32
STARTS = range(40, 510, 32)
DZ = 0.006
LEG = 240


def transfer(seed, L, schedule, record=False):
    _, m, old, loads, meta = build(seed, L)
    n = L * L
    rng = np.random.default_rng(seed * 317)
    d = mj.MjData(m)
    B = roles(L)
    ref = H * reference(L, seed + 970 if schedule == "shuffled" else schedule, HALF)
    d.qpos[:n] = ref[0]
    d.qpos[n + 2] = 0.021 + H - 2e-6
    servo = split(meta, ~B)
    meter = Meter(n, record)
    base = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    truth = change(m, old, rng)
    final = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    positions = [d.qpos[:n].copy()]
    signals = []
    contacts = []
    work = positive = 0.0
    pad_path = 0.0
    for k, (prev, goal) in enumerate(itertools.pairwise(ref)):
        if k < SHIFT:
            a = smooth((k + 1) / SHIFT)
            m.jnt_stiffness[:n] = (1 - a) * base[0] + a * final[0]
            m.tendon_stiffness[:] = (1 - a) * base[1] + a * final[1]
        e = goal - d.qpos[:n]
        servo += DT * 1.26e6 * e
        u = old @ goal + 28000.0 * e + 34.0 * ((goal - prev) / DT - d.qvel[:n]) + servo
        meter.step(m, d, u)
        step = d.qpos[:n] - positions[-1]
        work += u @ step
        positive += np.maximum(0.0, u * step).sum()
        pad_path += abs(step).sum()
        positions.append(d.qpos[:n].copy())
        u[~B if k < HALF else B] = np.nan
        signals.append(u)
        contacts.append(meter.ids)
    positions = np.array(positions)
    noisy = positions + rng.uniform(-2e-6, 2e-6, positions.shape)
    X = []
    Y = []
    bad = 0
    for start in STARTS:
        for rising, k in ((True, start), (False, 2 * HALF - start - WIDTH)):
            known = set(np.flatnonzero(B if rising else ~B))
            bad += sum(len(row & known) for row in contacts[k : k + WIDTH])
            x, y = reduce_window(
                noisy[k - 1 : k + WIDTH + 1], np.array(signals[k : k + WIDTH])
            )
            X.append(x)
            Y.append(y + rng.uniform(-0.010, 0.010, n) / H)
    X, Y = np.array(X), np.array(Y)
    update = fit(old, X, Y)
    quality = meter.metrics()
    quality.update(
        contaminated=bad,
        terminal_incoming=len(meter.ids & set(np.flatnonzero(B))),
        terminal_old=len(meter.ids & set(np.flatnonzero(~B))),
        positive_work_J=positive,
        net_work_J=work,
        actual_path_m=pad_path,
        max_reference_error_mm=1000 * abs(positions - ref).max(),
    )
    return (
        m,
        d,
        meta,
        old,
        truth,
        update,
        loads[0],
        quality,
        {"X": X, "Y": Y, "transfer": np.array(meter.trace)},
    )


def deliver(K, meta, load):
    """Move onto four designated tips, then physically lift the plate by 6 mm."""
    b = roles(meta["L"])
    x = H * b
    v = np.zeros(len(x))
    p = split(meta, b)
    z = H
    vz = 0.0
    drive = load > 0
    dest = H * drive
    recipe = [
        (H * (b | drive), p, H),
        (H * (b | drive), load, H),
        (dest, load, H),
        ((H + DZ) * drive, load, H + DZ),
        ((H + DZ) * drive, load, H + DZ),
    ]
    for goal, q, level in recipe:
        origin = x.copy()
        height = z
        for j in range(1, LEG + 1):
            s = smooth(j / LEG)
            zz = height + s * (level - height)
            nz = (zz - z) / DT
            pressure = (p + s * (q - p)) * (1 + (nz - vz) / DT / 9.81)
            y = origin + s * (goal - origin)
            nv = (y - x) / DT
            u = K @ x + M * (nv - v) / DT + D * nv + pressure
            yield u, zz
            z, vz, x, v = zz, nz, y, nv
        p = q


def score(m, d, K, meta, load, record):
    branch = copy.copy(d)
    meter = Meter(len(K), record)
    targets = []
    matches = []
    for k, (u, z) in enumerate(deliver(K, meta, load), 1):
        meter.step(m, branch, u)
        meter.rows[-1][1] -= 1000 * (z - H)
        if k in (3 * LEG, 4 * LEG, 5 * LEG):
            matches.append(meter.ids == set(np.flatnonzero(load)))
        if record and k % 5 == 0:
            targets.append(z)
    if branch.warning.number.any() or not np.isfinite(branch.qpos).all():
        raise RuntimeError("solver")
    result = meter.metrics()
    result["matches"] = matches
    return result, np.array(meter.trace), np.array(targets)


def trial(seed, L, schedule, record=False):
    m, d, meta, old, truth, update, load, survey, data = transfer(
        seed, L, schedule, record
    )
    u, v = np.nonzero(np.triu(truth < 0, 1))
    hidden = (u // L == v // L) & (roles(L)[u] == roles(L)[v])
    meta.update(
        schedule=schedule,
        exchange=survey,
        selected=meta["supports"][0],
        outcomes={},
        hidden_links=int(hidden.sum()),
    )
    for name, K in [("fit", update), ("old", old), ("exact", truth)]:
        if schedule != "coded" and name != "fit":
            continue
        result, track, z = score(m, d, K, meta, load, record)
        result.update(
            link_rmse=float(np.mean((truth[u, v] - K[u, v]) ** 2) ** 0.5),
            paired_edge_rmse=float(
                np.mean((truth[u[hidden], v[hidden]] - K[u[hidden], v[hidden]]) ** 2)
                ** 0.5
            ),
        )
        meta["outcomes"][name] = result
        if record:
            data.update({name: track, "target": z})
    if record:
        data.update(K=truth, estimate=update, old_K=old)
    return meta, data
