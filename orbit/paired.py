"""One prefix, alternative point goals. The simulator forks only at launch."""

import copy
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.audit import reference
from glide.drive import DT, LIMIT
from stranger.batch import dump
from stranger.policy import targets
from stranger.sense import Body, Frame

from .adaptive import EARLY, SLOW, TIMES, Generated, decide
from .bench import check, wave_for
from .identify import discover


def restrict(body, tip):
    """Include *all* descendants of the first moving ancestor, also siblings."""
    first = next(m for i, j, m, _ in body.labels if i == 0 and body.desc[m, tip])
    links = [0, *np.flatnonzero(body.desc[first])]
    lookup = {j: k for k, j in enumerate(links)}
    edges = []
    ports = []
    for i, j, m, *tail in body.edges:
        if j in lookup:
            edges.append((lookup[i], lookup[j], len(ports), *tail))
            ports.append(m)
    frame = Frame(
        np.zeros(len(ports)),
        np.tile(np.eye(3), (len(links), 1, 1)),
        body.start.p[links],
        None,
    )
    return Body(frame, edges, body.lim), lookup[tip], np.array(ports)


def select(body, ids, packet):
    tip = int(np.flatnonzero(ids[0] == int(packet["target"]))[0]) + 1
    small, t, ports = restrict(body, tip)
    end = targets(
        small, np.array([t]), packet["goal"][None], packet["measurements"][3, 0, ports]
    )
    return small, t, ports, end


def execute(b, landmark, goal, ports, program):
    """Run only in the evaluation harness. Zero input leaves other branches free."""
    sim = copy.deepcopy(b)
    sim.target = landmark
    sim.goal = goal
    path, forces = program
    commands = np.zeros((len(forces), b.n))
    commands[:, ports] = forces
    nominal = []
    for x in path:
        y = np.zeros_like(commands)
        y[:, ports] = x
        nominal.append(y)
    remaining = sim.error()
    idle = np.ones(sim.n, dtype=bool)
    idle[ports] = False
    idle_peak = 0.0
    drift = 0.0
    worst = 0.0
    for j, u in enumerate(commands, 1):
        sim.step(u)
        q = sim.qv()[0]
        idle_peak = max(idle_peak, float(max(abs(q[idle]))))
        if j < len(forces):
            drift = max(drift, float(max(abs(q[ports] - path[0][j]))))
        if j >= 1500:
            mj.mj_kinematics(sim.m, sim.d)
            if j == 1500:
                arrival = sim.error()
            worst = max(worst, sim.error())
    err = float(np.max(abs(reference(sim, nominal)[:, ports] - forces)))
    return {
        "remaining": remaining,
        "arrival": arrival,
        "hold": worst,
        "maximum": err,
        "idle_peak": idle_peak,
        "drift": drift,
    }


def observe(b, seed):
    wave = wave_for(b.n, np.random.default_rng(231 * seed))
    kick = np.random.default_rng(seed * 538)
    truth = []
    samples = []
    payload = {}
    for tick in range(TIMES[-1] + 1):
        t = tick * DT / SLOW
        p, vref = wave(t)
        z = min(1.0, t / 0.22)
        w = z * z * (3 - 2 * z)
        q, v = b.qv()
        if tick in (0, EARLY[1], EARLY[3]):
            mj.mj_kinematics(b.m, b.d)
            (_, x), k = b.frame(0.0)
            payload[f"cloud{len(truth)}"] = x
            truth.append(k)
        speed = (w * vref + 6 * z * (1 - z) * p / 0.22) / SLOW
        u = 5300 * (w * p - q) + 165 * (speed - v)
        if tick in TIMES:
            u += kick.uniform(-22, 22, b.n)
        u = np.clip(u, -LIMIT, LIMIT)
        b.step(u)
        if tick in TIMES:
            samples.append((q, v, (b.qv()[1] - v) / DT, u))
            if tick >= EARLY[-1]:
                mj.mj_kinematics(b.m, b.d)
                yield {**payload, "measurements": np.asarray(samples)}, truth


def trial(seed):
    b = Generated("mixed", seed, 10)
    indices = [0, 2, 9]
    # Detached goal synthesis, before the shared history begins.
    detached = copy.deepcopy(b)
    goal_positions = detached.pose(
        np.random.default_rng(51 * seed).uniform(-0.40, 0.40, b.n), np.eye(3)[2]
    )[0]
    out = {"seed": seed, "goals": [{"passed": False, "decisions": []} for _ in indices]}
    plans = []
    packet = {}
    try:
        for packet, truth in observe(b, seed):
            x = packet["measurements"]
            if len(x) == 4:
                tasks = np.array([np.flatnonzero(truth[0] == j)[0] for j in indices])
                goals = goal_positions[b.markers[indices]]
                body, ids, _, *_ = discover(
                    [packet[f"cloud{i}"] for i in range(3)],
                    np.stack([np.zeros(b.n), x[1, 0], x[3, 0]]),
                    tasks[0],
                    0.0,
                )
                points, tree = check(b, body, ids, truth)
                out.update(labels=body.labels, ids=ids, points=points, tree=tree)
                for item, task, goal in zip(out["goals"], tasks, goals, strict=True):
                    plan = select(body, ids, {**packet, "target": task, "goal": goal})
                    plans.append(plan)
                    item.update(target=task, goal=goal, ports=plan[2])
            for j, (item, plan) in enumerate(zip(out["goals"], plans, strict=True)):
                if "samples" in item:
                    continue
                small, t, ports, end = plan
                command, diag = decide(small, t, item["goal"], end, x[:, :, ports])
                item["decisions"].append(diag)
                if command is not None:
                    item.update(samples=len(x), commit=b.ticks * DT)
                    item.update(
                        execute(b, b.markers[indices[j]], item["goal"], ports, command)
                    )
                    item["passed"] = bool(
                        tree
                        and points
                        and item["hold"] <= 0.002
                        and item["maximum"] <= 0.055
                    )
            if all("samples" in g for g in out["goals"]):
                break
        if plans:
            packet.update(targets=tasks, goals=goals)
    except (ValueError, RuntimeError) as e:
        out["error"] = str(e)
    return out, packet


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    (dest / "paired").mkdir(exist_ok=True, parents=True)
    with (dest / "paired.jsonl").open("w") as f:
        for seed in range(102000, 102016):
            r, p = trial(seed)
            np.savez_compressed(dest / "paired" / str(seed), **p)
            print(dump(r), file=f, flush=True)
            print(
                seed,
                [(g.get("samples"), g["passed"], g.get("hold")) for g in r["goals"]],
                r.get("error"),
                flush=True,
            )
