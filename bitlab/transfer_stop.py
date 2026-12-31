"""Recheck the frozen rule and its physical consequences on every new layout.

One eight-body contact solver per lane. No counterfactual cache or state
transfer from the simulator used to select thresholds.
"""

import sys
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from benchmarks import probe_native as plant
from examples.probe_motion import shared_schedule

from .check import require
from .controller import local_guard
from .unseen import settings


def lane_run(task):
    params, lane = task
    return simulate(params, lane, [0, *(1 << i for i in range(8))])


def simulate(params, lane, masks, lag=12, first=None):
    seed, initial, cap, scale = params
    schedule = shared_schedule(seed)[:8, 8 * lane : 8 * lane + 8]
    model = plant.world(8)
    owner = plant.owners(model, 8)
    for i in range(8):
        body = model.body(f"cart_{i}").id
        model.body_mass[body] *= scale
        model.body_inertia[body] *= scale
    mj.mj_setConst(model, mj.MjData(model))
    y = np.full(8, lane * 0.8)
    distance = []
    contacts = np.zeros((len(masks), 3), dtype=int)
    travel = np.zeros((len(masks), 3))
    state = mj.mjtState.mjSTATE_INTEGRATION
    saved = np.empty(mj.mj_stateSize(model, state))
    for h, mask in enumerate(masks):
        capped = [i for i in range(8) if (mask >> i) & 1]
        d = mj.MjData(model)
        q = d.qpos.reshape(8, 9)
        q[:, 0] = -np.r_[0.0, np.cumsum(initial[lane])]
        q[:, 1] = y

        def observe():
            n = plant.cross_contacts(d, owner)
            if n and first is not None and first[j] is None:
                first[j] = sorted(
                    next(
                        [int(a), int(b)]
                        for a, b in owner[d.contact.geom]
                        if a >= 0 and b >= 0 and a != b
                    )
                )
            return n

        j = 0

        def advance(speed=None, warm=False):
            if speed is not None:
                if not warm:
                    for i in capped:
                        speed[i] = min(speed[i], cap)
                d.ctrl[:] = plant.control(q, speed, y).ravel()
            hits = 0
            for _ in range(20):
                mj.mj_step(model, d)
                hits += observe()
            return hits

        for _ in range(10):
            require(not advance(np.full(8, 0.60), warm=True), "warm-up contact")
        for cmd in schedule:
            for _ in range(4):
                require(not advance(np.where(cmd, 0.85, 0.35)), "probe contact")
        gaps = q[:-1, 0] - q[1:, 0]
        distance.append(gaps)
        choice = np.flatnonzero(local_guard(gaps, schedule[-1, 1:])) + 1
        mj.mj_getState(model, d, saved, state)
        for j, guarded in enumerate(([], choice, np.arange(1, 8))):
            mj.mj_setState(model, d, saved, state)
            x = q[:, 0].sum()
            for _ in range(40):
                u = np.full(8, 0.85)
                for i in guarded:
                    u[i] = np.clip(4 * (q[i - 1, 0] - q[i, 0] - 0.56), 0, 0.85)
                contacts[h, j] += advance(u)
            travel[h, j] = q[:, 0].sum() - x
            for i in capped:
                d.ctrl.reshape(8, 2)[i] = 0
            for _ in range(lag):
                contacts[h, j] += advance()
            d.ctrl[:] = 0
            for _ in range(12):
                contacts[h, j] += advance()
            mj.mj_forward(model, d)
            contacts[h, j] += observe()
            require(np.isfinite(q).all() and not d.warning.number.any(), "solver")
    return np.array(distance), contacts, travel


if __name__ == "__main__":
    tasks = [(params, lane) for params in settings() for lane in range(8)]
    results = []
    with ProcessPoolExecutor(6) as pool:
        for i, row in enumerate(pool.map(lane_run, tasks)):
            results.append(row)
            if (i + 1) % 8 == 0:
                print((i + 1) // 8, flush=True)
    np.savez_compressed(
        sys.argv[1],
        **{
            name: np.stack(data).reshape(36, 8, 9, -1)
            for name, data in zip(("gaps", "contacts", "travel"), zip(*results))
        },
    )
