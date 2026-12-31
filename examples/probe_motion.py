"""Continuous, lane-local wheel simulation for count-only diagnosis."""

import itertools
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from kinetape import Edit, Tape

from .mujoco_fleet import Fleet

N = 64
D = 8
LANES = 8
WARM = 10
SLOTS = 24
PER = 4
T = WARM + SLOTS * PER
VEL = 12
SPEEDS = np.array([0.35, 0.85])
H = [(), *((i,) for i in range(N)), *itertools.combinations(range(N), 2)]
L = [(), *((i,) for i in range(D)), *itertools.combinations(range(D), 2)]
ROWS = np.array(
    [
        [L.index(tuple(x % D for x in h if x // D == lane)) for lane in range(LANES)]
        for h in H
    ]
)
ROOT = Path(__file__).resolve().parents[1]


def schedule(seed):
    rng = np.random.default_rng(seed)
    a = np.empty((SLOTS, N), dtype=np.uint8)
    for t in range(0, SLOTS, 4):
        for lane in range(LANES):
            # Two high requests per block for every cart. Exactly half high per lane.
            block = np.array(
                [[1, 1, 0, 0], [1, 0, 1, 0], [1, 0, 0, 1], [0, 1, 0, 1]], dtype=np.uint8
            )
            block = np.concatenate([block, 1 - block])
            a[t : t + 4, lane * D : (lane + 1) * D] = block[rng.permutation(8)][
                :, rng.permutation(4)
            ].T
    return a


def run_lane(arg, horizon=T):
    if not WARM <= horizon <= T:
        raise ValueError("invalid rollout prefix")
    lane, sch, gap, cap, friction, scale, singles = arg
    car = Fleet()
    car.m.geom_friction[:, 0] *= friction
    car.m.body_mass[1] *= scale
    car.m.body_inertia[1] *= scale
    mj.mj_setConst(car.m, car.d)
    start = []
    for i in range(D):
        d = mj.MjData(car.m)
        x = -gap * i if np.ndim(gap) == 0 else -sum(gap[lane, :i])
        d.qpos[:2] = [x, 0.8 * lane]
        d.qvel[0] = 0.123
        if car.pack(d)[VEL] != 0.123:
            raise RuntimeError("unexpected state layout")
        d.qvel[0] = 0.0
        start.append(car.pack(d))
    a = np.zeros((T, D, 2))
    a[:, :, 1] = lane * 0.8
    a[:, :, 0] = 0.6
    a[WARM:, :, 0] = SPEEDS[sch[:, lane * D : (lane + 1) * D]].repeat(PER, axis=0)
    tape = Tape(car, start, a[:horizon])
    calls = 0
    values = []
    for fault in L[:9] if singles else L:
        edits = [
            Edit(t, i, [cap, lane * 0.8])
            for i in fault
            for t in range(WARM, horizon)
            if a[t, i, 0] > cap
        ]
        z = tape.fork(edits)
        calls += z.evaluations
        values.append(z.states[:, :, [0, 1, 5, 6, 7, 8, 9, VEL]])
    return np.stack(values), calls + horizon * D


def run(sch, workers=6, gap=0.85, cap=0.48, friction=1.0, scale=1.0, singles=False):
    with ProcessPoolExecutor(workers) as pool:
        x = list(
            pool.map(
                run_lane,
                [(i, sch, gap, cap, friction, scale, singles) for i in range(LANES)],
            )
        )
    return np.stack([r[0] for r in x]), sum(r[1] for r in x)


def select(values, h):
    return np.concatenate(
        [values[lane, q] for lane, q in enumerate(ROWS[H.index(tuple(h))])], axis=1
    )


def save_scene(values, h, frame, target):
    a = select(values, h)[frame]
    w, x, y, z = a[:, 3:7].T
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    out = dict(
        positions=np.c_[a[:, :3], yaw].tolist(),
        faults=list(h),
        time_s=frame * 0.04,
        speeds=a[:, -1].tolist(),
        history=select(values, h)[: frame + 1, :, -1].tolist(),
        tick=frame,
        scenario="nominal",
    )
    target.write_text(json.dumps(out, indent=2) + "\n")


def shared_schedule(seed=74):
    """Every ordered pair of distinct command types occurs once as neighbors."""
    types = (np.arange(LANES)[:, None] + np.array([0, 1, 7, 2, 6, 3, 5, 4])) % D
    return schedule(seed)[:, types.flatten()]


def without_feedback(sch, gap):
    """Two continuous wheel simulations per cart, with the range input removed."""
    fleet = Fleet()
    v = np.empty((2, N, T))
    for failed in range(2):
        for i in range(N):
            d = mj.MjData(fleet.m)
            d.qpos[:2] = [-gap * (i % D), 0.8 * (i // D)]
            for t in range(T):
                u = 0.6
                if t >= WARM:
                    u = SPEEDS[sch[(t - WARM) // PER, i]]
                    if failed:
                        u = min(0.48, u)
                fleet.advance(d, (u, 0.8 * (i // D)), ())
                v[failed, i, t] = d.qvel[0]
    return v[:, :, WARM:].reshape(2, N, SLOTS, PER)


def speeds(states):
    return states[:, :, WARM + 1 :, :, -1].reshape(LANES, len(L), SLOTS, PER, D)


def readings(v, thresholds, ticks):
    slot = np.arange(SLOTS)
    sampled = v[:, :, slot, np.asarray(ticks) - 1, :]
    counts = (sampled > np.asarray(thresholds)[None, None, :, None]).sum(-1)
    return counts[np.arange(LANES), ROWS].sum(1)


def library(v, grid=False, margin=0.01):
    """Deduplicate columns, keeping a wide interval for each count vector."""
    cols = []
    meta = []
    for t in range(SLOTS):
        options = {}
        for k in (3, 2, 1, 0):
            x = v[:, :, t, k, :]
            if grid:
                candidates = np.arange(290, 841, 5) / 1000
            else:
                values = np.unique(x)
                candidates = ((values[:-1] + values[1:]) / 2)[
                    np.diff(values) >= 2 * margin
                ]
            for th in candidates:
                m = np.abs(x - th).min()
                if m < margin:
                    continue
                counts = (x > th).sum(-1)
                col = counts[np.arange(LANES), ROWS].sum(1)
                if col[0] != 32:
                    continue
                key = col.tobytes()
                if key in options and options[key][0] > m:
                    continue
                options[key] = m, k, th, col
        for m, k, th, col in options.values():
            meta.append((t, k + 1, th, m))
            cols.append(col)
    return np.stack(cols, axis=1), np.array(meta)
