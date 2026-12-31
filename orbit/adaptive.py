"""Commit only when observed equations determine the candidate effort program."""

import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.audit import reference
from glide.drive import DT, LIMIT, trajectory
from glide.dynamics import regressor
from nameless.models import SOURCES
from stranger.batch import dump
from stranger.policy import targets
from stranger.sim import numbers, unit

from .approach import SLOW
from .bench import Scene, check, wave_for
from .identify import discover

EARLY = [352, 768, 1400, 1984]
TIMES = EARLY + [1984 + 150 * j for j in range(1, 11)]


class Generated(Scene):
    """Same interface and port count across different depths and axis families."""

    def __init__(self, shape, seed, n=8):
        self.n = n
        rng = np.random.default_rng(seed)
        self.photo = np.random.default_rng(41 * seed)
        self.order = rng.permutation(n)
        self.port = np.argsort(self.order)
        self.gain = rng.choice([-1.0, 1.0], n) * rng.uniform(0.75, 1.08, n)
        self.home = np.zeros(n)
        self.parent = {
            "mixed": [-1, -1, 1, -1, *range(3, n - 1)],
            "star": [-1] * n,
            "pairs": [-1 if j % 2 == 0 else j - 1 for j in range(n)],
            "planar": list(range(-1, n - 1)),
            "chain": list(range(-1, n - 1)),
        }[shape]
        axes = unit(rng, n)
        if shape == "planar":
            axes[:] = [0.0, 1.0, 0.0]
        self.offset = rng.uniform(-0.065, 0.065, (n, 6, 3))
        self.markers = np.arange(n) * 6 + self.photo.integers(0, 6, n)
        self.target = int(self.markers[-1])

        def link(j):
            p = rng.uniform(-0.065, 0.065, 3) + [0.122, 0.0, 0.0]
            c = rng.uniform(-0.046, 0.046, 3)
            mass = rng.uniform(0.16, 0.65)
            children = "".join(link(k) for k in range(n) if self.parent[k] == j)
            return f"""<body pos="{numbers(p)}" name="b{j}">
<joint axis="{numbers(axes[j])}" damping="{rng.uniform(1.5, 4)}" armature="{rng.uniform(0.1, 0.18)}" stiffness="{rng.uniform(0.2, 4.0)}"/>
<inertial pos="{numbers(c)}" mass="{mass}" diaginertia="0.001 0.0012 0.0014"/>
{children}</body>"""

        xml = (
            '<mujoco><option timestep="0.0005" integrator="Euler"><flag eulerdamp="disable"/></option><worldbody>'
            + "".join(link(k) for k in range(n) if self.parent[k] < 0)
            + "</worldbody></mujoco>"
        )
        self.m = m = mj.MjModel.from_xml_string(xml)
        self.bodies = m.jnt_bodyid
        self.d = mj.MjData(m)
        self.goal = self.pose(rng.uniform(-0.4, 0.4, n), np.eye(3)[2])[0][self.target]
        self.d = mj.MjData(m)
        mj.mj_forward(m, self.d)
        self.ticks = 0
        self.peak = self.travel = self.work = 0.0
        self.trace = []
        self.positions = [np.zeros(n)]
        self.record()


def infer(packet):
    q = packet["measurements"][:4, 0]
    clouds = [packet[f"cloud{i}"] for i in range(3)]
    body, ids, tip, *_ = discover(
        clouds, np.stack([np.zeros_like(q[0]), q[1], q[3]]), int(packet["target"]), 0.0
    )
    endpoint = targets(body, np.array([tip]), packet["goal"][None], q[-1])
    return body, ids, tip, endpoint


def decide(body, tip, goal, end, measurements):
    q, v, a, u = measurements.transpose(1, 0, 2)
    X = regressor(body, q, v, a).reshape(len(q) * body.n, -1)
    U, s, V = np.linalg.svd(X, full_matrices=False)
    r = int(np.sum(s > 1e-10 * s[0]))
    V = V[:r]
    theta = ((U[:, :r].T @ u.ravel()) / s[:r]) @ V
    fit = float(np.max(abs(X @ theta - u.ravel())))
    speed = v[-1] + DT * a[-1]
    now = q[-1] + DT * speed
    diag = {"sample": len(q), "rank": r, "fit": fit}
    if np.linalg.norm(body.forward(end)[0][tip] - goal) > 0.0003:
        return None, {**diag, "why": "IK"}
    for order in (3, 5, 8, 12, 18, 24):
        path = trajectory(now, speed, end, order=order)
        if np.max(abs(path[0])) > 0.90:
            continue
        for stride in (47, 1):
            Y = regressor(body, *(x[::stride] for x in path)).reshape(-1, len(theta))
            residual = Y - (Y @ V.T) @ V
            gap = np.linalg.norm(residual, axis=1) / np.maximum(
                1.0, np.linalg.norm(Y, axis=1)
            )
            index = gap.argmax()
            diag["gap"] = float(gap[index])
            if diag["gap"] > 1e-8:
                direction = residual[index] / np.linalg.norm(residual[index])
                diag.update(
                    why="ambiguous",
                    previous=float(max(abs(X @ direction))),
                    future=float(abs(Y[index] @ direction)),
                    tick=int(index // body.n * stride),
                    port=int(index % body.n),
                )
                return None, diag
        if fit > 0.0002:
            return None, {**diag, "why": "fit"}
        forces = (Y @ theta).reshape(-1, body.n)
        if np.isfinite(forces).all() and np.max(abs(forces)) <= LIMIT:
            return (path, forces), {**diag, "why": "commit", "order": order}
    return None, {**diag, "why": "path"}


def run(b, name, seed):
    packet = {"goal": b.goal}
    truth = []
    samples = []
    wave = wave_for(b.n, np.random.default_rng(seed * 231))
    kick = np.random.default_rng(seed * 538)
    end = None
    out = {
        "seed": seed,
        "name": name,
        "n": b.n,
        "stop": "refused",
        "passed": False,
        "decisions": [],
    }
    try:
        for tick in range(TIMES[-1] + 1):
            t = tick * DT / SLOW
            p, vref = wave(t)
            z = min(1.0, t / 0.22)
            weight = z * z * (3 - 2 * z)
            ref = weight * p
            speed = (weight * vref + 6 * z * (1 - z) * p / 0.22) / SLOW
            if end is not None:
                z = min(1.0, (tick - EARLY[-1]) / 900.0)
                weight = 0.73 * z * z * (3 - 2 * z)
                speed = (1 - weight) * speed + 0.73 * 6 * z * (1 - z) * (end - ref) / (
                    DT * 900
                )
                ref = (1 - weight) * ref + weight * end
            q, v = b.qv()
            if tick in (0, EARLY[1], EARLY[3]):
                mj.mj_kinematics(b.m, b.d)
                (_, x), k = b.frame(0.0)
                packet[f"cloud{len(truth)}"] = x
                truth.append(k)
                if not tick:
                    packet["target"] = int(np.flatnonzero(k == b.n - 1)[0])
            u = 5300 * (ref - q) + 165 * (speed - v)
            if tick in TIMES:
                u += kick.uniform(-22, 22, b.n)
            u = np.clip(u, -LIMIT, LIMIT)
            b.step(u)
            if tick not in TIMES:
                continue
            samples.append((q, v, (b.qv()[1] - v) / DT, u))
            if tick < EARLY[-1]:
                continue
            packet["measurements"] = np.array(samples)
            mj.mj_kinematics(b.m, b.d)
            if end is None:
                body, ids, tip, end = infer(packet)
                out.update(labels=body.labels, ids=ids, tip=tip, at_four=b.error())
            command, diag = decide(body, tip, b.goal, end, packet["measurements"])
            out["decisions"].append(diag)
            if command is None:
                continue
            path, forces = command
            matched, tree = check(b, body, ids, truth)
            out.update(
                remaining=b.error(),
                points=matched,
                tree=tree,
                endpoint=end,
                commit=b.ticks * DT,
            )
            arrival, hold, drift = b.run(forces, path)
            err = float(np.max(abs(reference(b, path) - forces)))
            out.update(
                arrival=arrival,
                hold=hold,
                drift=drift,
                maximum=err,
                stop="open-loop",
                passed=bool(matched and tree and hold <= 0.002 and err <= 0.055),
            )
            break
    except (ValueError, RuntimeError) as e:
        out["stop"] = str(e)
    out.update(trace=b.trace, samples=len(samples), seconds=b.ticks * DT)
    return out, packet


SHAPES = ["star", "pairs", "planar", "chain"]


def trial(root, i, seed):
    if i < 8:
        return run(Scene(root, i, seed, 0.0), list(SOURCES)[i], seed)
    name = SHAPES[i - 8]
    return run(Generated(name, seed), name, seed)


if __name__ == "__main__":
    root, dest = map(Path, sys.argv[1:])
    (dest / "adaptive").mkdir(exist_ok=True, parents=True)
    with (dest / "adaptive.jsonl").open("w") as f:
        for i in range(12):
            for j in range(4):
                seed = 101000 + i * 4 + j
                r, p = trial(root, i, seed)
                np.savez_compressed(dest / "adaptive" / str(seed), **p)
                print(dump(r), file=f, flush=True)
                print(
                    seed,
                    r["name"],
                    r["samples"],
                    r["passed"],
                    r.get("maximum"),
                    r.get("hold"),
                    flush=True,
                )
