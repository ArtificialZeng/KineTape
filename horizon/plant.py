"""One open-loop emergency, one line, all local stop profiles. Units m and s."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np

from benchmarks.probe_native import cart_radius, cross_contacts, owners, world
from examples.mujoco_fleet import Fleet

DATA = Path(__file__).parent / "data"
N, D, PERIOD, HORIZON = 64, 25, 20, 720
DRIVE = 0.85 / 0.065
CLEARANCE = 0.40
# One long lane, heterogeneous pitches. No independent lane composition.
PITCH = 0.60 + ((np.arange(N - 1) * 37 + 11) % 21) / 100
X0 = -np.r_[0.0, PITCH.cumsum()]


def snapshots():
    f = Fleet()
    f.d.ctrl[:] = DRIVE
    mj.mj_step(f.m, f.d, nstep=1000)
    f.d.qpos[0] = 0.0
    seed = mj.MjData(f.m)
    mj.mj_copyData(seed, f.m, f.d)
    q = np.empty((D, HORIZON + 1, 9))
    for lag in range(D):
        mj.mj_copyData(f.d, f.m, seed)
        q[lag, 0] = f.d.qpos
        for t in range(HORIZON):
            if t == PERIOD * lag:
                f.d.ctrl[:] = 0.0
            mj.mj_step(f.m, f.d)
            q[lag, t + 1] = f.d.qpos
    return q, seed.qvel.copy(), seed.qacc_warmstart.copy()


def compile_contacts(q):
    """Conservative x broad phase, native MuJoCo geometry near the first event."""
    pair = world(2)
    owner = owners(pair, 2)
    data = mj.MjData(pair)
    span = 2 * cart_radius(pair, owner)
    if not span < CLEARANCE:
        raise ValueError("geometric envelope too large")
    velocities = q[:, 1:, 0] - q[:, :-1, 0]
    max_step = float(np.ptp(velocities, axis=0).max())
    if 2 * CLEARANCE - max_step <= span:
        raise ValueError("nonadjacent pairs require explicit treatment")
    near = []
    prehit = 1.0
    for p in np.unique(PITCH):
        gap = p + q[:, None, :, 0] - q[None, :, :, 0]
        alarm = gap < CLEARANCE
        caution = np.where(alarm.any(-1), alarm.argmax(-1), -1)
        contact = np.full((D, D), -1, dtype=int)
        # Plane does not break horizontal translation symmetry.
        for a, b in zip(*np.where(gap.min(-1) <= span)):
            for t in np.flatnonzero(gap[a, b] <= span):
                data.qpos[:9] = q[a, t]
                data.qpos[9:] = q[b, t]
                data.qpos[9] -= p
                mj.mj_fwdPosition(pair, data)
                if cross_contacts(data, owner):
                    contact[a, b] = t
                    break
        valid = (contact[:, :, None] < 0) | (
            np.arange(q.shape[1]) < contact[:, :, None]
        )
        prehit = min(prehit, float(gap[valid].min()))
        near.append((caution, contact))
    # At a first event no neighbor can be closer than prehit-step.
    if 2 * (prehit - max_step) <= span:
        raise ValueError("need nonneighbor collision tables")
    table = np.stack(near)[np.searchsorted(np.unique(PITCH), PITCH)]
    return table[:, 0], table[:, 1], span, max_step, prehit


def build(path):
    q, v, warm = snapshots()
    h, c, span, step, prehit = compile_contacts(q)
    np.savez_compressed(
        path,
        q=q,
        v=v,
        warm=warm,
        pitch=PITCH,
        H=h,
        contact=c,
        span=span,
        step=step,
        prehit=prehit,
    )
    print(
        json.dumps(
            dict(
                radius=span / 2,
                step=step,
                alarms=int((h >= 0).sum()),
                contacts=int((c >= 0).sum()),
                distinct_pitches=len(np.unique(PITCH)),
            )
        )
    )


if __name__ == "__main__":
    import sys

    build(sys.argv[1])
