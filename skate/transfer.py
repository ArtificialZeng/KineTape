"""A follow-up with a distributed change from a different generator."""

import argparse
import itertools
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from pivot.study import convert, truth
from weave.policy import join

from .changes import recover
from .plant import Testbed
from .policy import policy
from .study import audit, finish


class Changing(Testbed):
    def __init__(self, seed, group):
        super().__init__(seed, group)
        rng = np.random.default_rng(seed + 6497)
        count = int(rng.integers(12, 50))
        self.ticks = int(rng.integers(45, 426 - 5 * count)) + 5 * np.arange(count)
        self.path = np.cumsum(rng.gamma(rng.uniform(0.35, 4.0), size=count))
        self.path *= self.jump / self.path[-1]
        if group != "slow":
            self.ticks = np.array([self.lag])
            self.path = np.array([self.jump])

    def act(self, u):
        if self.mode != 2 or self.second is not None or len(u) != 455:
            return self.play(u)
        self.second = self.clock - self.launch + int(self.ticks[0])
        index = len(self.log)
        obs = [self.play(u[: self.ticks[0]])]
        self.onset = None
        for v, begin, end in zip(self.path, self.ticks, np.r_[self.ticks[1:], len(u)]):
            self.modes[2][0].qpos_spring[self.flexidx] = self.shift + v
            obs.append(self.play(u[begin:end]))
        raw = join(obs)
        self.log[index:] = [(2, u, *raw)]
        return raw


def annotate(row):
    """Use actual simulator ticks even when a segment ends between samples."""
    for name in ("cone", "step"):
        v = row[name]
        if isinstance(v, str) or "second" not in v:
            continue
        start = int(v["second"] - row["ticks"][0])
        edges = [0, start, *(start + int(j) for j in row["ticks"]), start + 455]
        end = start + len(v["trace"]) * 455
        edges.append(end + 100)
        clock = [
            j for lo, hi in itertools.pairwise(edges) for j in range(lo + 5, hi + 1, 5)
        ]
        assert len(clock) == len(v["distances"])
        v["sample_ticks"] = clock
        v["at_stop"] = v["hold"][0]
    return row


def case(args):
    seed, group, out = args
    files = {}
    r = Changing(seed, group)
    row = truth(r)
    row.update(
        seed=seed,
        group=group,
        goal=r.goal,
        ticks=r.ticks,
        profile=r.path,
        change=r.jump,
    )
    state, info = policy(6, r.goal.copy(), r.act, r.guide, r.attach, "prepare")
    if state == "ready":
        alt = deepcopy(r)
        old = info.copy()
        s, i = finish(alt, old, True)
        row["step"] = audit(alt, s, i, "step", files)
        state, info = finish(r, info, recover)
        idx = next(j for j, z in enumerate(r.log) if z[0] == 2 and len(z[1]) == 455)
        assert all(
            np.array_equal(a, b) for a, b in zip(alt.log[idx][1:], r.log[idx][1:])
        )
        row["world_axis"] = r.direction
    row["cone"] = audit(r, state, info, "cone", files)
    row.setdefault("step", "cone")
    for name in ("cone", "step"):
        v = row[name]
        if isinstance(v, str) or "second" not in v:
            continue
        for key in ["detected", "lag_error", "change_mm"]:
            v.pop(key, None)
        start = v["second"] - r.ticks[0]
        times = start + np.arange(455)
        target = np.r_[0.0, r.path][
            np.searchsorted(r.ticks, np.arange(455), side="right")
        ]
        estimated = sum((amt * (times >= t) for t, amt in v["events"]), np.zeros(455))
        v["estimate"] = estimated
        errors = (
            np.linalg.norm(
                target[:, None] * r.direction - estimated[:, None] * v["axis"], axis=1
            )
            * 1.0e3
        )
        v.update(net_mm=errors[-1], profile_rms_mm=np.sqrt(np.mean(errors**2)))
    if out:
        np.savez_compressed(out / f"{seed}.npz", **files)
    return annotate(row)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, default=1)
    args = p.parse_args()
    if args.out:
        args.out.mkdir(exist_ok=True, parents=True)
    order = np.random.default_rng(23591).permutation(
        ["slow"] * 64 + ["jump"] * 32 + ["steady"] * 32
    )
    cases = [(2365000 + j, str(group), args.out) for j, group in enumerate(order)]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(case, cases))
    Path("skate/transfer.json").write_text(
        json.dumps(rows, default=convert, allow_nan=False, separators=(",", ":")) + "\n"
    )
