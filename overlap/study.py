"""Frozen handover experiment. Ground truth stays in the evaluator."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from beam.study import clipped, score
from catfall.motion import HZ
from cove.study import corridor
from moor.study import trace, xy
from spindle.policy import Wait
from wake.study import name

from .fit import infer_scale
from .plant import Exchange
from .policy import deliver, handover, prepare


def compare(m, est, log):
    true = (1 - m.theta) * m.p
    measured = est.h * est.model.body.delta
    log["miss"] = float(abs(m.goal * (true / measured - 1)))
    log["retention_error"] = (
        float(abs(m.retained - est.retained)) if est.retained is not None else None
    )
    if est.c is None:
        return
    try:
        g = infer_scale(est.a, est.b, est.c)
        b = est.b / g
        far = est.model.body.site >= 0
        sealed = (1 - b) * est.homes[-1] * (g if far else 1)
        log["sealed_miss"] = float(abs(m.goal * (true / sealed - 1)))
    except Wait:
        log["sealed_refusal"] = True


def trial(m, r, cache, packet):
    log = r["active"] = {"success": False}

    def read(u):
        assert m.tick == 0 and len(u) == 4 * HZ
        x, a = clipped(m, u)
        base, z = cache.setdefault("empty", (x, a))
        log.update(
            empty_gap=float(abs(x - base).max()), acc_gap=float(abs(a - z).max())
        )
        assert log["empty_gap"] < 1e-8 and log["acc_gap"] < 0.001
        packet["acc"] = z
        return base, z

    def move(u):
        start = m.tick
        x = m.move(u)
        base = cache.setdefault((r["layout"], start), x)
        log["gap"] = max(log.get("gap", 0.0), float(abs(x - base).max()))
        assert log["gap"] < 1e-8
        return base

    try:
        hist, f = prepare(m.n, read, move, log)
        if log["need"] and r["regime"] in ("sealed", "drain"):
            alt = m.fork()
            temp = deepcopy(hist)
            q = r["quiet"] = {"need": True}
            try:
                val = handover(temp, f, alt.move, alt.exchange, q, quiet=True)
                compare(alt, val, q)
            except Wait as ex:
                q["reason"] = str(ex)
            q["tube"] = float(
                corridor(trace(alt.record)[alt.grasp :], alt.b_start, alt.goal).max()
            )
            packet["quiet_obs"] = temp.obs[len(hist.obs) :].astype("f4")
        est = handover(hist, f, m.move, m.exchange, log)
        compare(m, est, log)
        k, h = deliver(hist, f, m.goal, m.turn, m.move, log, est)
        v, mass = k.body.physical(k.law.cargo, h)
        log.update(
            fraction_error=float(abs(m.theta - 1 / (1 + h))),
            stroke_error=float(max(abs(v - m.v))),
            mass_error=float(max(abs(mass - m.mass / m.load))),
        )
    except Wait as ex:
        log["reason"] = str(ex)
    log.update(seconds=m.tick / HZ)
    packet["obs"] = np.vstack([a[1] for a in m.record])
    packet["cmd"] = np.vstack([a[0] for a in m.record]).astype("f4")
    if not hasattr(m, "grasp"):
        return
    r.update(start=xy(m.b_start), phi=float(m.pickup[2]), drift=m.drift)
    path = trace(m.record)[m.grasp :]
    packet["path"] = path.astype("f4")
    if "commit" in log:
        log["probe_tube"] = float(
            corridor(path[: log["commit"] - m.grasp], m.b_start, m.goal).max()
        )
    if "route" in log:
        log.update(score(path, len(path) - 2900 * log["route"], r, 0.001))


def cases():
    for start, n, noise, regime in [
        (2251000, 24, 1, "drain"),
        (2252000, 12, 1, "sealed"),
        (2253000, 16, 10, "drain"),
        (2254000, 8, 1, "aligned"),
    ]:
        for j in range(n):
            yield start + j, noise, regime


def group(seed, noise, regime, out):
    matched = {}
    rows = []
    for layout, kind in [
        ("near", "light"),
        ("near", "heavy"),
        ("far", "light"),
        ("far", "heavy"),
        ("tree", "tree"),
    ]:
        if regime == "aligned" and layout == "tree":
            continue
        s = seed + 500 if layout == "tree" else seed
        m = Exchange(s, kind, noise, layout, regime)
        r = {
            "seed": s,
            "layout": layout,
            "kind": kind,
            "n": m.n,
            "noise": noise,
            "regime": regime,
            "goal": xy(m.goal),
            "turn": m.turn,
            "theta": m.theta,
            "first": m.first_theta,
            "retained": m.retained,
            "event_ref": m.at - 1,
            "parent_ref": m.parent.tolist(),
            "site_ref": m.site,
            "delay_ref": m.delay.tolist(),
            "home_a": xy(m.first_p),
            "home_b": xy(m.p),
        }
        packet = {}
        trial(m, r, matched if s == seed else {}, packet)
        if regime == "aligned" and "path" in packet:
            z = packet["obs"]
            base = matched.setdefault(("aligned", layout), z)
            r["aligned_gap"] = float(
                abs(z[: min(len(z), len(base))] - base[: min(len(z), len(base))]).max()
            )
        np.savez_compressed(out / (name(r) + ".npz"), **packet)
        rows.append(r)
    return rows


def worker(args):
    case, out = args
    dest = out / f"{case[0]}.json"
    if dest.exists():
        return json.loads(dest.read_text())
    data = group(*case, out)
    part = dest.with_suffix(".tmp")
    part.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    part.replace(dest)
    return data


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    records = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for batch in pool.map(worker, [(case, args.out) for case in cases()]):
            records.extend(batch)
            if len(records) % 20 == 0:
                print(len(records), flush=True)
    (args.out / "scores.json").write_text(
        json.dumps(records, separators=(",", ":"), allow_nan=False) + "\n"
    )
