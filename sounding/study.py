"""Matched counterfactual sensor placements, one-shot measurement ablations and free motion."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from catfall.motion import HZ
from moor.policy import pivot
from moor.study import join, trace, xy
from spindle.policy import Wait

from .plant import Robot
from .policy import deliver, discover, measure, target

MODES = ("active", "home", "instant", "random")
FINAL = 0.001
YAW = 0.006
GUARD = 0.002


def cases():
    for base, n, noise in [(2191000, 40, 1), (2193000, 24, 10)]:
        for j in range(n):
            yield base + j, True, noise
            yield base + 1000 + j, False, noise


def checks(path, dest, heading):
    diff = abs(path[:, 1] + 1j * path[:, 2] - dest)
    window = slice(-HZ // 4, None)
    position = float(max(diff[window]))
    angle = float(max(abs(path[window, 0] - heading)))
    return {
        "error": position,
        "yaw": angle,
        "peak": float(max(diff)),
        "ok": position <= FINAL and angle <= YAW,
    }


def continuation(machine, k, mode, packet):
    sim = machine.fork()
    log = {"status": "stop", "success": False, "queries": 0}
    sampled = []

    def move(u):
        x = sim.move(u)
        sampled.append(x[-1])
        return x

    def ping():
        log["queries"] += 1
        return sim.ping()

    try:
        random_pose = (
            np.random.default_rng(machine.seed + 813114).choice(
                [-0.38, 0.38], size=machine.n
            )
            if mode == "random"
            else None
        )
        h, start = measure(k, move, ping, mode, log, random_pose)
        theta = 1 / (1 + h)
        v, mass = k.body.physical(k.law.cargo, h)
        log.update(
            theta=theta,
            theta_error=abs(theta - sim.theta),
            stroke_error=float(max(abs(v - sim.v))),
            mass_error=float(max(abs(mass - sim.mass / sim.load))),
            h=h,
        )
        act = target(k, machine.goal, machine.turn, h)
        first = len(sim.record)
        log["place"] = deliver(act, start, sim.follow)
        pre = trace(sim.record[first:])
        x0 = sim.start + sim.goal
        phi = sim.dock[2]
        placement = checks(pre, x0, phi)
        log.update(placement=placement)
        after = len(sim.record)
        route, status = pivot(act, sim.turn, log["place"][-1], sim.follow)
        tail = pre[-HZ // 4 :]
        if sim.record[after:]:
            tail = np.vstack((tail, trace(sim.record[after:])))
        score = checks(tail, x0, phi + sim.turn)
        log.update(
            turn=score,
            route=route,
            status=status,
            seconds=sim.tick / HZ,
            success=bool(placement["ok"] and score["ok"] and score["peak"] <= GUARD),
        )
        packet[mode + "_place"] = pre[-HZ // 4 :].astype("f4")
        packet[mode + "_turn"] = tail.astype("f4")
    except Wait as ex:
        log["status"] = str(ex)
    if mode == "active" and sim.record:
        u, _, x, _ = join(sim.record)
        packet["command"] = u[::20].astype("f4")
        packet["actual"] = x[::20].astype("f4")
        packet["motion"] = trace(sim.record)[::20].astype("f4")
    if sampled:
        packet[mode + "_sample"] = sampled[0]
    return log


def experiment(seed, kind, site, noise):
    m = Robot(seed, kind, noise, site, range_sd=0.004)
    blocks = []

    def observe(cmd):
        y, a = m.observe(cmd)
        blocks.append(a)
        return y, a

    history, k = discover(m.n, m.goal, observe)
    _, obs, x, _ = join(m.record)
    acc = np.concatenate(blocks)
    packet = {"obs": obs, "acc": acc}
    row = {
        "seed": seed,
        "kind": kind,
        "layout": site,
        "noise": noise,
        "history": history,
        "state": history[-1]["state"],
        "n": m.n,
        "site": m.site,
        "parent": m.parent.tolist(),
        "mass": (m.mass / m.load).tolist(),
        "v": list(map(xy, m.v)),
        "theta": m.theta,
        "delta": xy(m.theta * m.p),
        "offset": xy(m.offset),
        "bias": xy(m.bias),
        "start": xy(m.start),
        "goal": xy(m.goal),
        "phi": float(m.dock[2]),
        "turn": m.turn,
        "event": m.at - 1,
        "range_error": m.range_error,
    }
    if k is not None:
        model = k.body
        row.update(
            fit_site=model.site,
            fit_parent=model.parent.tolist(),
            fit_delta=xy(model.delta),
            b=list(map(xy, k.law.cargo)),
            s=model.score.tolist(),
            fit_center=xy(model.center),
            fit_slopes=list(map(xy, model.slopes)),
            scatter=model.scatter,
        )
        for mode in MODES if model.h is None else ("active",):
            row[mode] = continuation(m, k, mode, packet)
    return row, packet, (obs, acc, x)


def filename(r):
    return f"{r['seed']}-{r['kind']}-{r['layout']}.npz"


def worker(arg):
    case, out = arg
    seed, pair, noise = case
    path = out / f"{seed}.json"
    if path.exists():
        return json.loads(path.read_text())
    rows = []
    for site in ("far", "side") if pair else ("any",):
        for kind in ("light", "heavy") if pair else ("tree",):
            row, packet, signals = experiment(seed, kind, site, noise)
            if kind == "light":
                first = signals
                ref = row
            if kind == "heavy":
                row["gap"] = {
                    name: float(abs(a - b).max()) if a.shape == b.shape else None
                    for name, a, b in zip(
                        ["obs", "acc", "true"], first, signals, strict=True
                    )
                }
                row["hypothetical_lower"] = float(
                    abs(complex(*row["goal"]))
                    * abs(row["theta"] - ref["theta"])
                    / (row["theta"] + ref["theta"] - 2 * row["theta"] * ref["theta"])
                )
                if "read_pose" in row.get("active", {}) and "read_pose" in ref.get(
                    "active", {}
                ):
                    row["pose_gap"] = float(
                        max(
                            abs(
                                np.asarray(row["active"]["read_pose"])
                                - ref["active"]["read_pose"]
                            )
                        )
                    )
            np.savez_compressed(out / filename(row), **packet)
            rows.append(row)
    tmp = path.with_suffix(".part")
    tmp.write_text(json.dumps(rows, allow_nan=False, separators=(",", ":")))
    tmp.replace(path)
    return rows


def run(out, jobs):
    out.mkdir(parents=True, exist_ok=True)
    results = []
    with ProcessPoolExecutor(jobs) as pool:
        for i, items in enumerate(pool.map(worker, [(c, out) for c in cases()])):
            results.extend(items)
            if i % 8 == 7:
                print(i + 1, len(results), flush=True)
    (out / "scores.json").write_text(
        json.dumps(results, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    run(args.out, args.jobs)
