"""Fresh hidden single-drive cases. The controller never sees the plant or the other logs."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from .airframe import Airframe
from .model import POWER, REST, distance
from .solo import solo

HERE = Path(__file__).parent
N = 6


class Bench:
    def __init__(self, seed, n=N):
        f = self.f = Airframe(seed, n)
        self.live = int(np.random.default_rng(seed + 20007).integers(n))
        f.cuts[:] = 0
        f.cuts[self.live] = np.inf
        self.moves = []
        self.cycles = 0
        self.active = 0.0
        self.trail = []
        self.peaks = np.zeros(n)

    def burst(self, j, k):
        f = self.f
        if j != self.live or f.dt != 0.001:
            raise ValueError("Burst on unavailable port or wrong sample period")
        self.cycles += k
        f.m.opt.timestep = f.dt
        for first in range(0, k, 64):
            count = min(64, k - first)
            controls = np.zeros((count * 160, f.n))
            controls[:, j] = np.tile(np.repeat([POWER, -POWER], 80), count)
            data, _ = rollout(f.m, f.d, f.state, controls)
            p = data[0]
            f.now += len(p) * f.dt
            if abs(p[-1, 0] - f.now) > 1e-7:
                raise ArithmeticError("Time drift")
            f.state = p[-1].copy()
            self.peaks = np.maximum(self.peaks, np.max(abs(p[:, 14 + f.n :]), axis=0))
            f.peak = max(f.peak, float(max(self.peaks)))
            f.travel = max(f.travel, float(np.abs(p[:, 8 : 8 + f.n]).max()))
        f.advance(j, REST, 0.0)
        f.now += REST
        self.trail.append(f.state.copy())

    def execute(self, j, k, xs, tag):
        f = self.f
        t = f.now
        for x in xs or [None]:
            if k:
                self.burst(j, k)
            if x is not None:
                f.send([(j, x)], tag)
                self.trail.append(f.state.copy())
            f.samples.clear()
        if j == self.live:
            self.active += 0.16 * k * max(1, len(xs)) + sum(1.7 + x for x in xs)
        self.moves.append([j, k, xs, tag, t, f.now, len(self.trail)])
        return f.observe(tag)

    def finish(self, info, path):
        f = self.f
        result = f.summary()
        q = float(abs(f.hold[:, 8 : 8 + f.n]).max())
        result.update(
            closure=q,
            success=result["success"] and q <= 0.001,
            live=self.live,
            log=info,
            cycles=self.cycles,
            passive_speed=float(np.delete(self.peaks, self.live).max()),
            time_on=self.active,
            moves=self.moves,
        )
        result["pass"] = result["success"] and info["status"] == "arrived"
        R = Rotation.from_quat(f.hold[-1, 4:8], scalar_first=True).as_matrix()
        z = f.z
        axis = z["A"][:, self.live]
        axis = axis / np.linalg.norm(axis)
        result["required_tilt"] = float(np.arccos(np.clip(axis @ f.goal @ axis, -1, 1)))
        result["goal_degrees"] = float(np.rad2deg(distance(np.eye(3), f.goal)))
        result["terminal"] = distance(R, f.goal)
        np.savez_compressed(
            path,
            **z,
            cuts=f.cuts,
            trail=self.trail,
            hold=f.hold,
            observations=[Q for _, _, Q in f.readings],
            peaks=self.peaks,
        )
        return result


def case(args):
    i, out = args
    seed = 2431000 + i
    b = Bench(seed)
    info = solo(b.f.goal, b.f.n, b.execute)
    return dict(seed=seed, **b.finish(info, out / f"{seed}.npz"))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for r in pool.map(case, [(i, a.out) for i in range(48)]):
            print(
                r["seed"], r["pass"], round(r["seconds"], 1), r["degrees"], flush=True
            )
            rows.append(r)
    (HERE / "single.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
