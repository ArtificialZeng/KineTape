"""Generate the audited 24-cart MuJoCo replay. Run python -m viewer.make_mujoco."""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from examples.mujoco_fleet import (
    DEPTH, HALF_TRACK, LANE_WIDTH, SPEED, STATE, SUBSTEPS, WHEEL_RADIUS,
    brake_edits, fresh_fleet, match, require, scenario,
)
from kinetape import Edit, Tape
from viewer.build import build

OUT = Path(__file__).resolve().parents[1] / "results"
TICKS = 156
OFFSET = 22
# Conservative radius around the chassis origin. The three terms bound the
# box, skids, and wheels respectively, including pitch and roll. See Fleet.XML.
RADIUS = max(
    math.hypot(.15, .082, .015 + .030),
    math.hypot(.12, .045) + .020,
    math.hypot(WHEEL_RADIUS, HALF_TRACK + .018),
)


def recorded_fleet():
    """Stagger two lanes so a leading cart can merge without overlapping."""
    model, initial, actions = scenario(ticks=TICKS)
    actions[:OFFSET, DEPTH:2 * DEPTH, 0] = 0
    actions[:OFFSET, 3 * DEPTH:, 0] = 0
    return Tape(model, initial, actions)


def audit_steps(model, states):
    """Replay stored wheel controls at 500 Hz and check every sampled centre gap.

    This is separate from the timing and evaluation counts. The replay starts
    with persistent MjData for each cart, using the controls saved in the *next*
    integration state. Check every endpoint against the source at 25 Hz.
    """
    frames, n, _ = states.shape
    cars = fresh_fleet(model, n, DEPTH)
    stored = mj.MjData(model.m)
    endpoints = np.empty_like(states)
    endpoints[0] = [model.pack(car) for car in cars]
    wheel_ids = np.flatnonzero(model.m.geom_type == mj.mjtGeom.mjGEOM_CYLINDER)
    require(len(wheel_ids) == 2, "expected two wheels")
    samples = np.empty((SUBSTEPS, n, 2))
    i, j = np.triu_indices(n, k=1)
    closest = math.inf
    contacts = 0
    yaw = np.zeros((frames, n))
    for t in range(1, frames):
        for k, car in enumerate(cars):
            mj.mj_setState(model.m, stored, states[t, k, 2:], STATE)
            car.ctrl[:] = stored.ctrl
            for s in range(SUBSTEPS):
                mj.mj_step(model.m, car)
                samples[s, k] = car.qpos[:2]
            if any(car.warning.number):
                raise RuntimeError(f"MuJoCo warning at tick {t}, car {k}")
            contacts += int(all(wheel in car.contact.geom for wheel in wheel_ids))
            endpoints[t, k] = model.pack(car)
            w, x, y, z = car.qpos[3:7]
            yaw[t, k] = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        closest = min(closest, float(np.linalg.norm(samples[:, i] - samples[:, j], axis=-1).min()))
    match("wheel-control replay", endpoints, states)
    require(closest > 2 * RADIUS, f"unsafe sampled centre distance {closest}")
    require(contacts > 0, "no samples with both wheels in contact")
    return {
        "minimum_substep_gap_m": closest,
        "both_wheels_contact_samples_25hz": contacts,
        "wheel_control_replay_byte_equal": True,
        "yaw": yaw.tolist(),
    }


def interventions():
    lane = 1
    yield "换道", "领车从第 3 道并入第 2 道", [
        Edit(t, 2 * DEPTH, np.array([SPEED, LANE_WIDTH * lane]))
        for t in range(30, TICKS)
    ]
    yield "领车", "第 1 道 · 领车暂停", brake_edits(lane=0, rank=0, start=20, duration=25)
    yield "队中", "第 4 道 · 第三台车暂停", brake_edits(lane=3, rank=2, start=60, duration=24)
    yield "尾车", "第 2 道 · 尾车暂停", brake_edits(lane=1, rank=5, start=48, duration=25)


def main():
    tape = recorded_fleet()
    dt = float(tape.model.m.opt.timestep * SUBSTEPS)
    data = {
        "dt": dt, "radius": RADIUS, "bounds": [-3.35, -.1, 4.95, 3 * LANE_WIDTH + .1],
        "base": tape.states[:, :, :2].tolist(), "full_evals": tape.h * tape.n,
        "physics": {
            "name": "MuJoCo", "version": mj.__version__, "substeps": SUBSTEPS,
            "offset_ticks": OFFSET, "lane_width_m": LANE_WIDTH, "depth": DEPTH,
            **audit_steps(tape.model, tape.states),
        },
        "cases": [],
    }
    for title, label, edits in interventions():
        branch = tape.fork(edits)
        full = tape.rerun(edits)
        match(label, branch.states, full.states)
        require(full.evaluations == data["full_evals"], f"{label}: incomplete reference")
        require(0 < branch.evaluations <= full.evaluations, f"{label}: invalid count")
        changed = np.any(branch.states.view(np.uint64) != tape.states.view(np.uint64), axis=-1)
        agent = edits[0].i
        if title == "换道":
            target = slice(DEPTH, 2 * DEPTH)
            loss = tape.states[-1, target, 0] - branch.states[-1, target, 0]
            require(np.count_nonzero(loss > .01) >= 3, "expected a cross-lane response")
            require(abs(branch.states[-1, agent, 1] - LANE_WIDTH) < .08, "merge unfinished")
        elif title == "尾车":
            require(changed.any(axis=0).sum() == 1, "tail intervention propagated upstream")
        else:
            require(changed.any(axis=0).sum() >= 3, "no braking cascade")
        audit = audit_steps(tape.model, branch.states)
        data["cases"].append({
            "title": title, "label": label, "agent": agent, "t": edits[0].t,
            "end": edits[-1].t + 1, "states": branch.states[:, :, :2].tolist(),
            "changed": changed.tolist(), "evals": int(branch.evaluations),
            "fork_vs_rerun_byte_equal": True, **audit,
        })
        print(f"{label}   #{agent:02d}   {branch.evaluations}/{full.evaluations} evaluations   "
              f"{changed.sum(1).max()} peak   {audit['minimum_substep_gap_m']:.6f} m minimum gap",
              flush=True)
    OUT.mkdir(exist_ok=True)
    page = build(data)
    (OUT / "replay.json").write_text(
        json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False),
        encoding="utf-8",
    )
    (OUT / "replay.html").write_text(page, encoding="utf-8")


if __name__ == "__main__":
    main()
