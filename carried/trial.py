"""Loaded calibration while the free payload stays on the same MuJoCo plant."""

import copy

import mujoco as mj
import numpy as np

from relay.experiment import DT, build
from relay.model import extension, grid

from .code import design, estimate

H = 0.012
M, D = 0.034, 8.0
MOVE = 140
HOLD = 140
WINDOW = 64
WARM = 180
RAMP = 90
EXEC = 240
LIMIT = 45.0


def geometry(L):
    return (np.indices((L, L)).reshape(2, -1).T - (L - 1) / 2) * 0.04


def split(meta, mask):
    W = np.vstack((np.ones(mask.sum()), geometry(meta["L"])[mask].T))
    y = np.r_[1.0, meta["com"]] * meta["mass"] * 9.81
    p = np.zeros(len(mask))
    p[mask] = np.linalg.lstsq(W, y, rcond=None)[0]
    if np.min(p[mask]) <= 0 or np.linalg.norm(W @ p[mask] - y) > 1e-8:
        raise ValueError("unbalanced group")
    return p


def change(plant, old, rng):
    n = len(old)
    # Joint grounds as well as coupled, adjacent edges change simultaneously.
    after = old.copy()
    mult = rng.uniform(0.63, 1.37, n)
    after[np.diag_indices(n)] += old.sum(1) * (mult - 1.0)
    plant.jnt_stiffness[:n] *= mult
    links = [(i, j) for i, j in grid(int(n**0.5))[1] if old[i, j] < 0]
    gain = rng.uniform(0.20, 1.80, len(links))
    plant.tendon_stiffness[:] *= gain
    for (i, j), ratio in zip(links, gain):
        delta = -old[i, j] * (ratio - 1)
        after[i, i] += delta
        after[j, j] += delta
        after[i, j] -= delta
        after[j, i] -= delta
    return after


class Meter:
    def __init__(self, n, record=False):
        self.n = n
        self.record = record
        self.rows = []
        self.trace = []
        self.ids = set()

    def step(self, m, d, u):
        d.ctrl[:] = u
        mj.mj_step(m, d)
        q = d.qpos[self.n :]
        height = 1000 * (q[2] - 0.021 - H)
        tilt = np.degrees(2 * np.arcsin(min(1.0, np.linalg.norm(q[4:6]))))
        self.ids = {int(min(c.geom)) for c in d.contact}
        # Independent scoring instrument, never used by either controller.
        normal = sum(
            (d.efc_force[c.efc_address] for c in d.contact if c.efc_address >= 0), 0.0
        )
        row = [d.time, height, tilt, d.ncon, abs(u).max(), normal]
        self.rows.append(row)
        if self.record and len(self.rows) % 5 == 0:
            flags = np.zeros(self.n)
            flags[list(self.ids)] = 1
            self.trace.append([*row, *q, *d.qpos[: self.n], *flags])

    def metrics(self):
        a = np.array(self.rows)
        return {
            "height_mm": abs(a[:, 1]).max(),
            "tilt_deg": a[:, 2].max(),
            "min_contacts": int(a[:, 3].min()),
            "peak_command": a[:, 4].max(),
            "min_normal_N": a[:, 5].min(),
        }


def reduce_window(x, u):
    """No acceleration/force sensor. Sum by parts in the discrete plant.
    x has the position immediately before and immediately after the window too.
    """
    k = len(u)
    w = np.sin(np.pi * (np.arange(k) + 1) / (k + 1)) ** 2
    w /= w.sum()
    z = np.pad(w, (1, 1))
    # Free actuator equation for implicit joint damping.
    coeff = (M / DT**2) * (2 * z - np.roll(z, 1) - np.roll(z, -1)) + (D / DT) * (
        z - np.roll(z, 1)
    )
    return (z @ x) / H, (w @ u + coeff @ x) / H


def smooth(t):
    return t**3 * (10 + t * (-15 + 6 * t))


def survey(
    m, d, old, meta, rng, record, ramp, *, park=None, jump=WARM, correlated=False
):
    n = len(old)
    P = design(meta["L"])
    ref = H * (np.ones(n) if park else P[:, 0])
    if park == "corners":
        ref = H - np.full(n, 0.00010)
        L = meta["L"]
        ref[[0, L - 1, n - L, n - 1]] = H
    d.qpos[:n] = ref
    d.qpos[n + 2] = 0.021 + H - 2e-6
    servo = split(meta, ref == H)
    if park == "corners":
        xy = geometry(L)[ref == H]
        force = meta["mass"] * 9.81
        servo[ref == H] = force * np.prod(1 + np.array(meta["com"]) / xy, axis=1) / 4
    meter = Meter(n, record)
    xbars = []
    ybars = []
    touch = []
    bad = 0
    change_at = jump

    def regulate(goal):
        nonlocal ref
        e = goal - d.qpos[:n]
        servo[:] += DT * 1.26e6 * e
        u = old @ goal + 28000.0 * e + 34.0 * ((goal - ref) / DT - d.qvel[:n]) + servo
        meter.step(m, d, u)
        ref = goal
        return u

    for _ in range(jump):
        regulate(ref)
    base = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    after = change(m, old, rng)
    if correlated:
        m.jnt_stiffness[:n] = 1.37 * base[0]
        after += np.diag(m.jnt_stiffness[:n] - after.sum(1))
    final = m.jnt_stiffness[:n].copy(), m.tendon_stiffness.copy()
    for j in range(1, ramp + 1):
        s = smooth(j / ramp)
        m.jnt_stiffness[:n] = (1 - s) * base[0] + s * final[0]
        m.tendon_stiffness[:] = (1 - s) * base[1] + s * final[1]
        regulate(ref)
    if park is not None:
        # Controller follows the same schedule without knowing the jump time.
        for _ in range(360 - jump):
            regulate(ref)
        transitions = [(H * P[:, 0], MOVE)]
        if park == "corners":
            transitions = [(np.maximum(ref, H * P[:, 0]), 40), (H * P[:, 0], MOVE - 40)]
        for end, duration in transitions:
            origin = ref
            for j in range(1, duration + 1):
                a = smooth(j / duration)
                regulate((1 - a) * origin + a * end)
    for k, mask in enumerate((P == 1).T):
        goal = H * P[:, k]
        if k:
            both = goal.copy()
            both[P[:, k - 1] == 1] = H
            for end in [both, goal]:
                origin = ref
                for j in range(1, MOVE + 1):
                    a = smooth(j / MOVE)
                    regulate((1 - a) * origin + a * end)
        for _ in range(HOLD - WINDOW - 1):
            regulate(goal)
        positions = [d.qpos[:n].copy()]
        regulate(goal)
        positions.append(d.qpos[:n].copy())
        controls = []
        union = set()
        for _ in range(WINDOW):
            u = regulate(goal)
            u[mask] = np.nan
            controls.append(u)
            positions.append(d.qpos[:n].copy())
            union.update(meter.ids)
        # Contact IDs here are used only for evaluation.
        group = set(np.flatnonzero(mask))
        touch.append([len(union & group), len(group)])
        bad += len(union - group)
        positions = np.array(positions) + rng.uniform(-2e-6, 2e-6, (WINDOW + 2, n))
        X, Y = reduce_window(positions, np.array(controls))
        xbars.append(X)
        ybars.append(Y + rng.uniform(-0.010, 0.010, n) / H)
    X = np.array(xbars).T
    Y = np.array(ybars).T
    K = estimate(X, Y)
    K[(K > 0) & ~np.eye(n, dtype=bool)] = 0
    if K.sum(1).min() <= 0:
        raise RuntimeError("not grounded")
    survey_metrics = meter.metrics()
    survey_metrics.update(
        roles=touch,
        contaminated=bad,
        max_pose_error=float(abs(P - X).max()),
        max_edge_or_diag_error=float(abs(K - after).max()),
        changed_at=change_at * DT,
        scan_end=d.time,
        lost_ticks=[k for k, row in enumerate(meter.rows, 1) if row[5] <= 0],
        jump_min_N=min(row[5] for row in meter.rows[jump : jump + 30]),
    )
    return K, after, survey_metrics, meter.trace, X, Y


def program(A, meta, pressures):
    """No post-survey state reads. First recruit four, then hand off three times."""
    n = len(A)
    last = design(meta["L"])[:, -1]
    x = H * last
    v = np.zeros(n)
    first = last == 1
    p = split(meta, first)
    script = []
    checks = []

    def leg(target, load, drive):
        nonlocal x, v, p
        origin = x.copy()
        for j in range(1, EXEC + 1):
            s = smooth(j / EXEC)
            elastic = A @ x
            nv = (M * v - DT * elastic) / (M + DT * D)
            desired = origin + s * (target - origin)
            nv[drive] = (desired[drive] - x[drive]) / DT
            u = elastic + M * (nv - v) / DT + D * nv + p + s * (load - p)
            u[~drive] = 0.0
            script.append(u)
            x = x + DT * nv
            v = nv
        p = load

    active = first
    for k, load in enumerate(pressures):
        b = load > 0
        pair = active | b
        driven = np.ones(n, dtype=bool) if k == 0 else pair
        z = extension(A, pair, H)[0]
        leg(z, p, driven)
        leg(z, load, driven)
        leg(extension(A, b, H)[0], load, driven)
        active = b
        checks.append((len(script), set(np.flatnonzero(b))))
    leg(x.copy(), p, active)
    return np.array(script), dict(checks)


def trial(seed, L, record=False, ramp=RAMP):
    _, m, old, pressures, meta = build(seed, L)
    d = mj.MjData(m)
    rng = np.random.default_rng(91 * seed)
    updated, true, stat, track, X, Y = survey(m, d, old, meta, rng, record, ramp)
    data = {"survey": np.array(track), "X": X, "Y": Y}
    outcomes = {}
    edge_oracle = true + np.diag(old.sum(1) - true.sum(1))
    for name, A in [
        ("updated", updated),
        ("stale", old),
        ("edge_oracle", edge_oracle),
        ("oracle", true),
    ]:
        branch = copy.copy(d)
        script, checks = program(A, meta, pressures)
        met = Meter(len(old), record)
        matched = []
        for j, u in enumerate(script, 1):
            met.step(m, branch, u)
            if j in checks:
                matched.append(checks[j] == met.ids)
        scores = met.metrics()
        scores["matches"] = matched
        outcomes[name] = scores
        if record:
            data[name] = np.array(met.trace)
        if branch.warning.number.any() or not np.isfinite(branch.qpos).all():
            raise RuntimeError("solver")
    meta.update(survey=stat, outcomes=outcomes, ramp_steps=ramp)
    if record:
        data.update(P=design(L), old=old, truth=true, recovered=updated)
    return meta, data
