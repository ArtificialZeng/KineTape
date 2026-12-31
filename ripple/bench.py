"""Continuous forward dynamics. No imposed state, reaction oracle or replay reset."""

import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from bough.bench import compare
from bough.live import Part, approach
from bough.plant import Grove
from bough.stroke import close, parent, tree
from fingertip.bench import ARMS, ERRORS, acquire
from glide.drive import DT, LIMIT
from nameless.models import SOURCES
from reach.flow import reach, segment
from stranger.batch import dump

from .learn import Stream
from .metric import graph, metric

CHECKS = (32, 44, 56)


class Plant(Grove):
    def driven(self, *args):
        raise AssertionError("ideal drives are forbidden")

    def step(self, u):
        self.peak = max(self.peak, float(np.max(abs(u))))
        super().step(u)


class Ripple(Part):
    def step(self, u):
        super().step(np.clip(u + self.tone[self.ticks], -LIMIT, LIMIT))


def launch(b, seed, out, packet, key="reach"):
    a = Ripple(b, np.arange(b.n), np.zeros(b.n), 0.0)
    gen = np.random.default_rng(913)
    a.tone = np.repeat(gen.choice([-44.0, 44.0], (CHECKS[-1] * 32, b.n)), 5, axis=0)
    match = key != "reach"
    if key == "plain":
        a.tone.fill(0.0)
    if key == "slow":
        a.tone = np.repeat(a.tone[::20], 20, axis=0)
    rng = np.random.default_rng(317 * seed)
    frames = [a.raw()[a.target] + rng.uniform(-5.0e-5, 5.0e-5, 3)]
    start = a.positions[0].copy()
    if not match:
        checks = out[key] = []
    limit = len(packet["reach_targets"]) if match else CHECKS[-1]
    targets = []
    for j in range(limit):
        end = (
            packet["reach_targets"][j]
            if match
            else reach(
                np.array(a.positions[::40]), np.array(frames), b.goal, b.destination, j
            )
        )
        wave = segment(start, end, a.ticks * DT, 0.08)
        acquire(a, frames, rng, wave, 4)
        start = end
        targets.append(end)
        if j + 1 not in CHECKS or (match and j + 1 < limit):
            continue
        q, u, p = np.array(a.allq), np.array(a.allu), np.array(frames)
        packet.update(
            {
                key + "_q": q,
                key + "_u": u,
                key + "_xyz": p,
                key + "_targets": np.array(targets),
            }
        )
        if match:
            return q, u
        d = {"step": j + 1, "miss": np.linalg.norm(p[-1] - b.goal)}
        checks.append(d)
        try:
            h = Stream(q, u, p)
        except ERRORS as exc:
            d["failure"] = str(exc)
            if j + 1 == limit:
                raise
            continue
        d.update(h.check())
        if d["switch"] or j + 1 == limit:
            out.update(
                seconds=a.ticks * DT,
                ports=h.vis,
                signal=h.signal,
                initial=np.linalg.norm(p[0] - b.goal),
                reach_peak=b.peak,
                rms_u=np.mean(u * u) ** 0.5,
            )
            return Part(b, h.vis, q[-1], a.ticks * DT), h


def ablate(root, i, seed, out, packet, h, key):
    """Matched time, same inferred path, rerun only the exploratory prefix."""
    q, u = launch(Plant(root, i, seed), seed, out, packet, key)
    D, S, versions, score, _ = graph(*metric(q, u), h.order)
    out[key] = {
        "depth": versions.max(0),
        "seen": S,
        "parents": tree(D, S, h.vis, h.guesses[0].motors),
        "evidence": score,
        "rms_u": np.mean(u * u) ** 0.5,
    }


def trial(root, i, seed, folder=None):
    out = {"seed": seed, "source": list(SOURCES)[i]}
    packet = {}
    try:
        b = Plant(root, i, seed)
        b.impact = 0.93 + 0.30 * (b.impact - 0.10) / 0.36
        out.update(
            n=b.n,
            truth=b.parents,
            path=b.port[: b.spine],
            goal=b.goal,
            destination=b.destination,
            mass=b.mass,
            impact=b.impact,
        )
        a, h = launch(b, seed, out, packet)
        body, law, p = approach(a, h, seed, out)
        out.update(
            seen=h.S,
            direct=h.D,
            direct_parent=parent(close(h.D)),
            versions=h.versions,
            evidence=h.evidence,
            grad=h.grad,
            model_rms=law.rms,
            parameters=law.theta,
            gain_truth=abs(b.gain[h.vis]),
            gain_fit=body.gains,
        )
        packet.update(q=np.array(a.allq), u=np.array(a.allu), xyz=p)
        for key in ("plain", "slow"):
            try:
                ablate(root, i, seed, out, packet, h, key)
            except ERRORS as exc:
                out[key + "_failure"] = str(exc)
        compare(a, h, body, law, seed, out, packet)
    except ERRORS as exc:
        out["failure"] = str(exc)
    if folder is not None:
        np.savez_compressed(folder / f"{seed}.npz", **packet)
        (folder / f"{seed}.json").write_text(dump(out) + "\n")
    return out


def job(args):
    d = trial(*args)
    print(
        d["seed"],
        d.get("ready"),
        d.get("seconds"),
        np.array_equal(d.get("parents"), d.get("truth")),
        d.get("depth"),
        d.get("failure", ""),
        [round(x.get("error", -1) * 1000, 2) for x in d.get("branches", {}).values()],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    args = [(root, i, 114000 + 5 * i + j, folder) for i in ARMS for j in range(5)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, args))
