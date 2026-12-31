"""Closed loop in eight uncoupled lanes. Each lane has eight contact-enabled carts."""

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from benchmarks import probe_native as plant

from .check import ROOT, replies, require, verify_tree
from .controller import diagnose, guard, load


def lane_trial(task):
    lane, fault = task
    model = plant.world(8)
    owner = plant.owners(model, 8)
    y = np.full(8, lane * 0.8)
    d = mj.MjData(model)
    q = d.qpos.reshape(8, 9)
    q[:, :2] = np.column_stack((-0.70 * np.arange(8), y))
    schedule = np.load(ROOT / "results/shared_speeds.npz")["schedule"][
        :, 8 * lane : 8 * lane + 8
    ]

    def tick(command=None):
        if command is not None:
            d.ctrl[:] = plant.control(q, command, y).ravel()
        hits = 0
        for _ in range(20):
            mj.mj_step(model, d)
            hits += plant.cross_contacts(d, owner)
        return hits

    def cap(speeds):
        if fault >= 0:
            speeds[fault] = min(speeds[fault], 0.48)
        return speeds

    for _ in range(10):
        require(tick(np.full(8, 0.60)) == 0, "warm-up contact")
    vx = []
    for commands in schedule:
        desired = cap(np.where(commands, 0.85, 0.35))
        for _ in range(4):
            require(tick(desired) == 0, "probe contact")
            vx.append(d.qvel.reshape(8, 8)[:, 0].copy())
    state = mj.mjtState.mjSTATE_INTEGRATION
    snap = np.empty(mj.mj_stateSize(model, state))
    mj.mj_getState(model, d, snap, state)
    trials = []
    for guarded in [[], *[[i] for i in range(1, 8)], list(range(1, 8))]:
        mj.mj_setState(model, d, snap, state)
        initial = q[:, 0].sum()
        hits = 0
        for _ in range(40):
            speeds = np.full(8, 0.85)
            for i in guarded:
                speeds[i] = np.clip(4 * (q[i - 1, 0] - q[i, 0] - 0.56), 0, 0.85)
            hits += tick(cap(speeds))
        progress = float(q[:, 0].sum() - initial)
        if fault >= 0:
            d.ctrl.reshape(8, 2)[fault] = 0.0
        for _ in range(12):
            hits += tick()
        d.ctrl[:] = 0.0
        for _ in range(12):
            hits += tick()
        mj.mj_forward(model, d)
        hits += plant.cross_contacts(d, owner)
        require(np.isfinite(q).all() and not d.warning.number.any(), "MuJoCo warning")
        trials.append(dict(guard=guarded, contact_rows=hits, travel=progress))
    return vx, trials


def run(dest):
    tasks = [(lane, i) for lane in range(8) for i in range(-1, 8)]
    with ProcessPoolExecutor(6) as pool:
        results = dict(zip(tasks, pool.map(lane_trial, tasks)))

    def key(label, lane):
        return lane, (label - 1) % 8 if label and (label - 1) // 8 == lane else -1

    v = np.array(
        [np.hstack([results[key(h, lane)][0] for lane in range(8)]) for h in range(65)]
    )
    np.savez_compressed(Path(dest).with_suffix(".npz"), v=v)
    policy = load(3)
    answer, margin = replies(v, policy[1])
    checked = verify_tree(policy, answer, 3)
    rows = []
    for h in range(65):
        guards = []
        for action in range(58):
            # 0 none, 1..56 one follower, 57 all followers.
            choices = []
            for lane in range(8):
                i = (
                    8
                    if action == 57
                    else (action - 1) % 7 + 1
                    if action and (action - 1) // 7 == lane
                    else 0
                )
                choices.append(results[key(h, lane)][1][i])
            guards.append(
                [
                    sum(r["contact_rows"] for r in choices),
                    sum(r["travel"] for r in choices),
                ]
            )

        # Healthy and tail cases need no guard. All other labels place one on the follower.
        def ask(t, theta, k):
            return int((v[h, t] > theta).sum() < k)

        command = guard(diagnose(ask, policy))
        rows.append(
            dict(
                label=h,
                command=command,
                allowed=[i for i, (c, _) in enumerate(guards[:57]) if not c],
                trials=guards,
            )
        )
    report = {}
    for name in ["none", "target", "all"]:
        m = [
            r["trials"][
                r["command"] if name == "target" else (0 if name == "none" else -1)
            ]
            for r in rows
        ]
        report[name] = dict(
            with_contacts=int(np.count_nonzero(np.array(m)[:, 0])),
            mean_fleet_travel=float(np.mean(np.array(m)[:, 1])),
        )
    return dict(summary=report, margin=margin, verified=checked, rows=rows)


if __name__ == "__main__":
    import sys

    result = run(sys.argv[1])
    print(result["summary"])
    Path(sys.argv[1]).write_text(json.dumps(result, separators=(",", ":")) + "\n")
