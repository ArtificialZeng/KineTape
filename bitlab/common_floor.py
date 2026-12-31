"""Drive all 64 rigid carts on one floor with the frozen, one-bit policy."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np

from benchmarks import probe_native as m

from .check import ROOT, require
from .controller import diagnose, guard, load, local_guard


@lru_cache(None)
def setup():
    model = m.world()
    owners = m.owners(model)
    schedule = np.load(ROOT / "results/shared_speeds.npz")["schedule"]
    return model, owners, schedule, load(3)


def trial(h, local=False, multiple=False, layout=None, bias=0.56):
    if multiple:
        require(local, "multi-cap run needs local decisions")
        limited = [i for i in range(64) if h >> i & 1]
    else:
        limited = [h - 1] if h else []
    if layout is None:
        model, owners, schedule, policy = setup()
        x_start = -0.70 * (m.INDEX % 8)
        limit = 0.48
    else:
        from examples.probe_motion import shared_schedule

        from .unseen import settings

        require(local and not multiple, "single-cap transfer")
        seed, gap, limit, scale = list(settings())[layout]
        model = m.world()
        owners = m.owners(model)
        for i in range(64):
            body = model.body(f"cart_{i}").id
            model.body_mass[body] *= scale
            model.body_inertia[body] *= scale
        mj.mj_setConst(model, mj.MjData(model))
        schedule = shared_schedule(seed)
        x_start = -np.column_stack((np.zeros(8), np.cumsum(gap, axis=1))).ravel()
    data = m.fresh(model, np.column_stack((x_start, m.LANE_Y)))
    first = [None] * 3
    j = 0

    def observe():
        hits = m.cross_contacts(data, owners)
        if hits and first[j] is None:
            first[j] = sorted(
                next(
                    [int(a), int(b)]
                    for a, b in owners[data.contact.geom]
                    if a >= 0 and b >= 0 and a != b
                )
            )
        return hits

    q = data.qpos.reshape(64, 9)
    vx = data.qvel.reshape(64, 8)[:, 0]
    t = 0

    def step(u=None):
        if u is not None:
            data.ctrl[:] = m.control(q, u).ravel()
        hits = 0
        for _ in range(20):
            mj.mj_step(model, data)
            hits += observe()
        return hits

    def capped(command):
        for i in limited:
            command[i] = min(command[i], limit)
        return command

    for _ in range(10):
        require(step(np.full(64, 0.6)) == 0, "warm-up collision")

    def advance(last):
        nonlocal t
        while t <= last:
            require(
                step(capped(np.where(schedule[t // 4], 0.85, 0.35))) == 0,
                "probe contact",
            )
            t += 1

    def sensor(tick, theta, k):
        require(tick >= t, "noncausal")
        advance(tick)
        return int((vx > theta).sum() < k)

    if local:
        advance(31)
        followers = [i for i in range(64) if i % 8]
        chosen = [
            n + 1
            for n, i in enumerate(followers)
            if local_guard(q[i - 1, 0] - q[i, 0], schedule[7, i])
        ]
        if not multiple:
            require(len(chosen) <= 1, "multiple guards")
        decision = chosen if multiple else (chosen[0] if chosen else 0)
        action = [followers[k - 1] for k in chosen]
    else:
        decision = guard(diagnose(sensor, policy))
        advance(95)
        action = (
            [] if not decision else [8 * ((decision - 1) // 7) + (decision - 1) % 7 + 1]
        )
    if not multiple:
        require(decision == guard(h), "intervention error")
    state = mj.mjtState.mjSTATE_INTEGRATION
    snap = np.empty(mj.mj_stateSize(model, state))
    mj.mj_getState(model, data, snap, state)
    results = []
    for j, ids in enumerate([[], action, list(np.flatnonzero(m.INDEX % 8))]):
        mj.mj_setState(model, data, snap, state)
        x0 = q[:, 0].sum()
        hits = 0
        for _ in range(40):
            u = np.full(64, 0.85)
            for i in ids:
                u[i] = np.clip(
                    4 * (q[i - 1, 0] - q[i, 0] - (bias if j == 1 else 0.56)), 0, 0.85
                )
            hits += step(capped(u))
        travel = float(q[:, 0].sum() - x0)
        for i in limited:
            data.ctrl.reshape(64, 2)[i] = 0
        for _ in range(12):
            hits += step()
        data.ctrl[:] = 0
        for _ in range(12):
            hits += step()
        mj.mj_forward(model, data)
        hits += observe()
        require(not data.warning.number.any() and np.isfinite(q).all(), "solver")
        results.append([hits, travel])
    if layout is not None:
        return dict(
            layout=layout,
            limited=limited,
            guarded_ids=action,
            bias=bias,
            first_contacts=first,
            trials=results,
        )
    if multiple:
        return dict(mask=f"{h:016x}", guarded_ids=action, trials=results)
    return dict(label=h, command=decision, trials=results)


if __name__ == "__main__":
    multi = "--multiple" in sys.argv
    labels = list(range(65))
    if multi:
        rng = np.random.default_rng(7815)
        labels = [
            int(str(x) * 8, 16)
            for x in ["ff", "55", "aa", "0f", "f0", "81", "66", "db"]
        ]
        labels += [int.from_bytes(rng.bytes(8), "little") for _ in range(8)]
    with ProcessPoolExecutor(2 if multi else 6) as pool:
        rows = []
        for row in pool.map(
            trial,
            labels,
            [multi or "--local" in sys.argv] * len(labels),
            [multi] * len(labels),
        ):
            rows.append(row)
            if len(rows) % 8 == 1:
                print(len(rows), flush=True)
    Path(sys.argv[1]).write_text(json.dumps(rows, separators=(",", ":")) + "\n")
