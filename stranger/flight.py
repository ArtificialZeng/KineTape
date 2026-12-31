"""First encounter with measurements taken during motion."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from .batch import SHAPES, dump, run, summary
from .inflight import Moving
from .policy import Policy
from .sense import Limits
from .sim import DT, KP, MAX_CTRL, Bench

PERIOD = 285


class Flight(Bench):
    def move(self, goal, feed=None):
        if feed is not None:
            return super().move(goal, feed)
        if not self.movement:
            self.ref = self.q().copy()
        before = self.metric(self.positions(self.d))
        for i in range(PERIOD):
            q = self.q()
            self.ref += np.clip(0.009 * (goal - self.ref), -0.00135, 0.00135)
            u = np.clip(KP * (self.ref - q), -MAX_CTRL, MAX_CTRL)
            if i == PERIOD - 1:
                mj.mj_forward(self.m, self.d)
                f = self.sample()
                speed = self.d.qvel[self.i] / self.g
            self.d.ctrl[:] = u
            mj.mj_step(self.m, self.d)
            now = self.q()
            self.travel += float(abs(now - q).sum())
            self.work += float(np.maximum(0.0, u * (now - q)).sum())
            self.peak = max(self.peak, float(abs(u).max()))
            self.maxq = max(self.maxq, float(abs(now).max()))
            if (
                self.d.warning.number.any()
                or not np.isfinite(now).all()
                or self.maxq > 1.05
            ):
                raise RuntimeError("dynamic-limit")
            if i % 16 == 0:
                self.record()
        last = self.d.qvel[self.i] / self.g
        mj.mj_forward(self.m, self.d)
        self.record()
        self.movement.append(
            {
                "start_error": before,
                "end_error": self.metric(self.positions(self.d)),
                "elapsed": PERIOD * DT,
                "speed": float(max(abs(speed))),
                "command": goal.tolist(),
            }
        )
        measurement = u + self.rng.uniform(
            -self.limits.meter, self.limits.meter, self.n
        )
        return Moving(f.q, f.R, f.p, measurement, speed, last)


def case(config):
    seed, n, shape = config
    b = Flight(seed, n, shape, Limits())
    pi = Policy(b.sample(), b.goal.tips, b.goal.points, b.limits)
    b.record()
    start = b.metric(b.positions(b.d))
    data, path, _ = run(b, pi, [], True, False)
    if pi.fit is not None:
        theta = np.r_[b.truth["mass"], b.truth["stiff"]]
        r = abs(pi.fit.y - pi.fit.X @ theta)
        data["dynamic_ratio"] = float(max(r / pi.fit.d))
        data["passed"] = data["passed"] and data["dynamic_ratio"] <= 1
    return {
        "seed": seed,
        "n": n,
        "shape": shape,
        "noise": "moving",
        "truth": b.truth,
        "start": start,
        "active": data,
    }, path


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    rows = []
    configs = [
        (85000 + 6 * i + j, 6 + j, shape)
        for i, shape in enumerate(SHAPES)
        for j in range(6)
    ]
    with ProcessPoolExecutor(4) as pool:
        for data, path in pool.map(case, configs):
            a = data["active"]
            print(
                data["seed"],
                data["shape"],
                a["stop"],
                a["probes"],
                a["passed"],
                flush=True,
            )
            rows.append(data)
            if data["n"] == 10:
                (dest / f"trace-{data['seed']}.json").write_text(dump(path) + "\n")
            with (dest / "inflight.jsonl").open("a" if len(rows) > 1 else "w") as f:
                f.write(dump(data) + "\n")
    (dest / "inflight_summary.json").write_text(
        json.dumps(summary(rows), indent=2) + "\n"
    )
