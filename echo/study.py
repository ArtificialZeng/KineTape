"""Private evaluator. Every arm gets one free approach and one loaded stroke."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from crossdrive.graph import carry
from crossdrive.policy import accept, plan
from crossdrive.rig import draw
from odometer.stop import CORE
from tare.policy import execute
from tare.proprio import detect
from unfold.agent import ERRORS, prepare
from unfold.contest import prefer, proposals
from unfold.rig import assess
from unfold.task import Request

from .match import track
from .policy import solve
from .rig import Machine, fork

ARMS = ("echo", "passive", "polynomial", "previous")


def cases():
    cohort = [
        (base + i, 6 + i % 3, family, mag, i % 2)
        for base, family, mag, count in [
            (1823200, "individual", 0.15, 32),
            (1831400, "coupled", 0.15, 32),
            (1851100, "clean", 0.0, 16),
        ]
        for i in range(count)
    ]
    return cohort + [
        (j, n, "development", 0.0, k)
        for j, n in [(1571753, 6), (1572364, 6), (1590703, 6), (1590715, 6)]
        for k in (0, 1)
    ]


def label(job):
    return f"{job[0]}-{job[4]}"


def prefix(s):
    from plumb.policy import smooth

    n = s.r.n
    a, u, t, _ = detect(n, s.read)
    raw = {"a": a, "u": u}
    if t is not None and t >= 1770:
        ref = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        raw.update(bridge=s.read(ref), bridge_ref=ref)
    return t, raw


def compare(s, raw, active):
    sim = s.fork()
    v = raw["u"][:1770].copy()
    a = raw["a"][: len(v)]
    b, v = track(a, v, sim.read) if active else (sim.read(v), v)
    diff = b[400:] - a[400:]
    mismatch = np.sqrt(np.mean(diff**2, axis=(0, 2)))
    return sim, dict(raw, b=b, v=v), mismatch


def predictor(key, raw, t, delta, turn):
    if key == "previous":
        c = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
        p = prefer(proposals(c, Request(c.approach, delta, turn)))
        if p is None:
            raise ValueError("no previous fit")
        return c, plan(c, p, delta, turn)
    return solve(raw, t, delta, turn, polynomial=key == "polynomial")


def run(key, record, sim, raw, g, target, t, delta, turn, pull):
    r = sim.r
    out = {"status": "unknown", "pass": False, "physical": False}
    try:
        c, p = predictor(key, raw, t, delta, turn)
        o = c.o
        actual = r.path.tolist()

        def canonical(order):
            v = []
            for i in order:
                if r.kind[i] == 1:
                    if not v or isinstance(v[-1], int):
                        v.append([])
                    v[-1].append(int(i))
                    v[-1].sort()
                else:
                    v.append(int(i))
            return v

        f = p.h.f
        anchor = min(actual)
        out.update(
            order=o.tolist(),
            exact=actual == o.tolist(),
            equivalent=canonical(actual) == canonical(o),
            mass_error=float(
                abs((f.mass / c.gain[anchor]) / (r.mass / sim.kp[anchor]) - 1)
            ),
            spin_error=float(
                np.max(
                    abs(np.linalg.norm(f.W, axis=1) - np.linalg.norm(r.W[o], axis=1))
                )
            ),
            risk=float(p.risk),
            ideal=assess(r, target, [p.q]),
        )
        record[key + "_plan"] = p.q
        if key == "echo":
            record.update(P=f.P, W=f.W, I=f.I, m=f.mass, up=f.up, gain=c.gain)
        trial = fork(sim, g)
        chunks = []

        def read(ref):
            obs = trial.read(ref)
            if key == "echo":
                chunks.append(obs)
            return obs

        try:
            q, stops, last, trace = carry(c, p, read)
            ok = accept(p, q, stops, trace)
            if not np.isfinite(q).all() or max(abs(q)) > 0.5:
                out.update(status="decline", error="motor limit")
                return out
            out.update(status="sent" if ok else "decline", ticks=len(trial.states))
            record[key + "_end"] = q
            hold = fork(trial, g)
            obs = execute(r.n, hold.read, last, q)
            held = np.array(hold.states[-200:])
            result = assess(r, target, g.image(held))
            tube = float(np.max(abs(held - q)))
            physical = bool(result["ok"] and tube <= 0.0004 and abs(held).max() <= 0.5)
            record[key + "_hold"] = held
            if key == "echo":
                record.update(stops=stops, final=obs, cmd=np.array(hold.commands))
            out.update(result, tube=tube, physical=physical)
            out["pass"] = bool(ok and physical and pull is None)
        finally:
            if key == "echo" and chunks:
                record.update(ref=np.array(trial.commands), obs=np.concatenate(chunks))
    except ERRORS as e:
        out.update(error=str(e))
    return out


def trial(job):
    seed, n, family, mag, idx, folder = job
    active = family != "development"
    mixed = family == "coupled"
    s = Machine(seed, n, "load", mag, mixed)
    twin = Machine(seed, n, "pull", mag, mixed)
    t, record = prefix(s)
    pull, ref, alarm, _ = detect(s.r.n, twin.read)
    record.update(pull=pull, pull_ref=ref)
    row = {
        "name": label(job),
        "seed": seed,
        "n": s.r.n,
        "family": family,
        "axes": n,
        "index": idx,
        "path": s.r.path.tolist(),
        "event": s.time,
        "estimated": t,
        "pull": alarm,
    }
    for k in ARMS:
        row[k] = {"status": "missing", "pass": False, "physical": False}
    if "bridge" in record and s.start is not None:
        approach = np.asarray([s.states[s.time - j] for j in (0, 19, 38)])
        gears, target, delta, turn = draw(s.r, approach, seed, seed >= 1590700)
        g = gears[idx]
        record.update(
            approach=approach,
            target=target,
            delta=delta,
            turn=turn,
            law=np.stack([g.ports, g.offset, g.width, g.amplitude]),
            phase=s.phase,
            frequency=s.frequency,
            amplitude=s.amplitude,
            mixing=s.P,
        )
        if g.second is not None:
            record.update(
                second=np.stack([g.second.offset, g.second.width, g.second.amplitude])
            )
        row["distance"] = float(1000 * np.linalg.norm(delta))
        e, ra, m = compare(s, record, True)
        p, rb, z = compare(s, record, False)
        row.update(active_gap=m.tolist(), passive_gap=z.tolist())
        record.update(b=ra["b"], v=ra["v"], passive_b=rb["b"], passive_v=rb["v"])
        xmax = max(
            float(np.max(abs(np.asarray(x))))
            for r in [s, twin, e, p]
            for x in [r.states, r.drive.q]
        )
        row["prefix"] = xmax
        if xmax < CORE:
            for k in ARMS if active else ["echo"]:
                sim, raw = (e, ra) if k == "echo" else (p, rb)
                row[k] = run(k, record, sim, raw, g, target, t, delta, turn, alarm)
        else:
            row["error"] = "prefix outside common interval"
    else:
        row["error"] = "no pickup"
    path = folder / row["name"]
    np.savez(path.with_suffix(".npz"), **record)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(row, allow_nan=False))
    tmp.replace(path.with_suffix(".json"))
    return row["name"], [row[k]["status"] + "+" * int(row[k]["pass"]) for k in ARMS]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    path = args.folder
    path.mkdir(parents=True, exist_ok=True)
    work = [
        (*job, path) for job in cases() if not (path / (label(job) + ".json")).exists()
    ]
    with ProcessPoolExecutor(args.jobs) as pool:
        for x in pool.map(trial, work):
            print(x, flush=True)
    rows = [json.loads((path / (label(job) + ".json")).read_text()) for job in cases()]
    (path / "scores.json").write_text(
        json.dumps(rows, indent=2, allow_nan=False) + "\n"
    )
