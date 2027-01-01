"""Fresh forward dynamics. Only the position stream and task enter the policy."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from spindle.policy import ancestry

from .motion import HZ
from .policy import ANGLE, GUARD, POSITION, approach, steer, survey
from .rig import Bearing


def cases():
    for group, start, size, sigma in [
        ("main", 2061000, 128, 1.0e-5),
        ("noise", 2062000, 64, 1.0e-4),
        ("drag", 2063000, 32, 1.0e-5),
        ("shock", 2064000, 24, 1.0e-5),
    ]:
        for i in range(size):
            drag = (
                np.random.default_rng(start + i).uniform(0.00045, 0.001)
                if group == "drag"
                else 0.0
            )
            yield group, start + i, "grid" if i % 2 else "random", sigma, drag


def pair(z):
    return [z.real, z.imag]


class Auditor:
    def __init__(self, m):
        self.m = m
        self.v = ancestry(m.parent) * m.v
        self.p = m.p + self.v[m.tip] @ m.dock[1:]
        self.goal = np.where(np.arange(m.n) == m.tip, m.goal, -m.goal)

    def errors(self, actual):
        return abs((actual[:, 1:] - self.m.dock[1:]) @ self.v.T / self.p - self.goal)

    def check(self, sim, start, e, q, yaw, idle, coast, packet, name):
        route = steer(e, q, yaw, self.m.target, sim.heading, idle)
        # Sample every simulation output frame, including approach settling.
        states = np.vstack([start[-HZ // 4 :]] + [r[2] for r in sim.record])
        errors = self.errors(states)
        terminal = errors[-HZ // 4 :, self.m.leaves]
        worst = float(np.max(terminal))
        shift = errors[:, self.m.tip] * abs(self.p)
        angles = states[:, 0] - self.m.target
        angle = float(max(abs(angles[-HZ // 4 :])))
        peak = float(shift.max())
        width = POSITION
        good = worst <= width and angle <= ANGLE
        packet[name + "_yaw"] = np.asarray([x[1][-1, 0] for x in sim.record])
        packet[name + "_trace"] = np.column_stack(
            (states[:, 0], shift, np.max(errors[:, self.m.leaves], axis=1))
        ).astype("f4")
        packet[name + "_pose"] = states[::20].astype("f4")
        row = {
            "route": route,
            "turns": len(route),
            "angle": angle,
            "error": worst,
            "peak": peak,
            "final": good,
            "pass": good and peak <= GUARD,
            "seconds": sim.tick / HZ,
            "momentum_residual": sim.momentum_residual(),
            "peak_port": float(abs(states[:, 1:]).max()),
        }
        if coast:
            sim.move(np.tile(q, (HZ * 18, 1)))
            coast_states = sim.record[-1][-1]
            row["after_hold"] = float(abs(coast_states[-1, 0] - self.m.target))
            row["coast_change"] = float(abs(coast_states[-1, 0] - states[-1, 0]))
            packet[name + "_coast"] = coast_states[:, 0].astype("f4")
        return row


def record(case):
    group, seed, family, sigma, drag = case
    m = Bearing(seed, family, sigma, drag=drag, shock=group == "shock")
    h, e, q = survey(m.n, m.goal, m.move)
    state = h[-1]["state"]
    cmd, obs, true = (np.vstack(part) for part in zip(*m.record, strict=True))
    packet = {"obs": obs, "actual": true[::20].astype("f4")}
    row = {
        "group": group,
        "seed": seed,
        "family": family,
        "sigma": sigma,
        "drag": drag,
        "n": m.n,
        "parent": m.parent.tolist(),
        "tip": m.tip,
        "mass": (m.mass / m.load).tolist(),
        "axes": list(map(pair, m.v / m.p)),
        "goal": pair(m.goal),
        "target": m.target,
        "history": h,
        "state": state,
        "event": m.at - 1,
        "peak_survey": float(abs(true[:, 1:]).max()),
        "tracking": float(np.sqrt(np.mean((true[:, 1:] - cmd) ** 2))),
        "overshoot": float(np.max(abs(true[:, 1:] - cmd))),
        "survey_momentum": m.momentum_residual(),
    }
    if e is None or m.dock is None:
        return row, packet
    audit = Auditor(m)
    row.update(
        estimated_parent=e.parent.tolist(),
        estimated_tip=e.tip,
        estimated_mass=e.mass.tolist(),
        estimated_axes=list(map(pair, e.axes)),
        structure=bool(np.array_equal(e.parent, m.parent) and e.tip == m.tip),
        radius=abs(audit.p),
        moment_ratio=float(e.scale),
        end=q.tolist(),
        dock=m.dock.tolist(),
    )
    # For drag decisions this continuation is a forced evaluator-only diagnostic.
    yaw = approach(q, m.tick, m.heading)
    actual = m.record[-1][-1]
    row["heading"] = yaw
    row["straight"] = float(max(abs(actual[-HZ // 4 :, 0] - m.target)))
    packet["approach"] = actual[::20].astype("f4")
    for idle, name in [(True, "idle"), (False, "null")]:
        if not idle and state != "go":
            continue
        row[name] = audit.check(
            m.fork(), actual, e, q, yaw, idle, group == "drag", packet, name
        )
    return row, packet


def worker(args):
    case, out = args
    stem = out / str(case[1])
    result = stem.with_suffix(".json")
    if result.exists():
        return json.loads(result.read_text())
    row, packet = record(case)
    np.savez_compressed(stem.with_suffix(".npz"), **packet)
    body = json.dumps(row, separators=(",", ":"), allow_nan=False)
    tmp = result.with_suffix(".part")
    tmp.write_text(body)
    tmp.replace(result)
    return row


def run(out, jobs):
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(jobs) as pool:
        for row in pool.map(worker, [(case, out) for case in cases()]):
            rows.append(row)
            if len(rows) % 16 == 0:
                print(len(rows), row["group"], flush=True)
    (out / "scores.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    args = argparse.ArgumentParser()
    args.add_argument("path", type=Path)
    args.add_argument("--jobs", type=int, default=4)
    opt = args.parse_args()
    run(opt.path, opt.jobs)
