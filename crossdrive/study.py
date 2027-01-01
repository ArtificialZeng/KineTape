"""Paired evaluator. Never pass hidden seeds, laws, states or target coordinates to policy."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from odometer.policy import carry as serial
from odometer.rig import fork
from odometer.stop import CORE, EPS
from odometer.study import TUBE, finish
from tare.blind import HiddenServo
from tare.proprio import detect
from unfold.agent import ERRORS, pickup, prepare
from unfold.contest import prefer, proposals
from unfold.rig import assess
from unfold.task import Request

from .graph import alternative, carry
from .policy import accept, plan
from .rig import bound, draw, primary

METHODS = (
    "active",
    "serial",
    "swapped",
    "frozen",
    "linear",
    "diagonal",
    "single",
    "home",
)
KEYS = ("slow", "fast")


def cohort():
    return [(seed, 6, False) for seed in primary(1570800, 36)] + [
        (1590700 + i, 6 + i % 3, True) for i in range(24)
    ]


def diagnostics(g, case, item, q, stop, data, raw, tag):
    o = case.o
    x = data["x"]
    all_x = np.zeros((len(x), len(item.q)))
    all_x[:, o] = x
    truth = np.ones_like(all_x)
    truth[:, g.ports] = g.at(all_x[:, g.ports])[1]
    truth = truth[:, o]
    raw[tag + "_truth"] = truth
    previous = np.maximum.accumulate(
        np.vstack([np.full(len(o), CORE), abs(x)]), axis=0
    )[:-1]
    used = (abs(x) > previous) & (data["ticks"][:, None] <= stop)
    error = abs(data["d"] - truth)[used]
    diff = abs(g.image(q)[o] - item.q[o])
    row = np.searchsorted(data["ticks"], stop)
    budget = (data["tail"] + data["err"])[row, np.arange(len(o))]
    return {
        "ready": accept(item, q, stop, data),
        "sv_min": float(data["sv"].min()),
        "knots": int(used.sum()),
        "over": int((error > EPS).sum()),
        "ratio_max": float(error.max(initial=0)),
        "unanchored": int((abs(x) > CORE).all(axis=1).sum()),
        "peak_active": int(used.sum(axis=1).max()),
        "outside": int((diff > budget + 1e-10).sum()),
        "last": float(g.image(q)[g.ports[-1]] - item.q[g.ports[-1]]),
        "end": float(q[g.ports[-1]]),
        "worst": float(diff.max()),
    }


def movement(sim, g, case, item, raw, tag):
    run = fork(sim, g)
    chunks = []

    def read(ref):
        obs = run.read(ref)
        chunks.append(obs)
        return obs

    note = {}
    try:
        q, stop, last, data = carry(case, item, read)
    except ERRORS as exc:
        note.update(error=str(exc), status="unknown")
        return run, None, None, None, None, note
    finally:
        note["ticks"] = len(run.states)
        if chunks:
            raw[tag + "_obs"] = np.concatenate(chunks)
            raw[tag + "_ref"] = np.array(run.commands)
    raw[tag + "_stop"] = stop
    for k, x in data.items():
        raw[tag + "_" + k] = x
    note.update(diagnostics(g, case, item, q, stop, data, raw, tag))
    note["status"] = "sent" if note["ready"] else "decline"
    return run, q, last, stop, data, note


def paired(sim, case, item, gears, goal, raw, row):
    runs = [
        movement(sim, g, case, item, raw, k) for k, g in zip(KEYS, gears, strict=True)
    ]
    for index, (key, g) in enumerate(zip(KEYS, gears, strict=True)):
        run, q, last, stop, data, note = runs[index]
        if q is not None:
            note["active"] = finish(
                run, goal, q, last, g, raw, key + "_active", note["ready"], True
            )
        source, anchor = (run, last) if q is not None else (sim, case.last)
        for m, u in (("frozen", item.q), ("swapped", runs[1 - index][1])):
            note[m] = finish(source, goal, u, anchor, g, raw, key + "_" + m)
        if data is not None:
            for m in ("linear", "home", "single", "diagonal"):
                try:
                    u = alternative(case, item, data, stop, m)
                    note[m] = finish(run, goal, u, last, g, raw, key + "_" + m)
                except ERRORS as e:
                    note[m] = {"pass": False, "sent": False, "error": str(e)}
        old = fork(sim, g)
        try:
            v, _steps, anchor = serial(case, item, old.read)
            note["serial"] = finish(old, goal, v, anchor, g, raw, key + "_serial")
        except ERRORS as exc:
            note["serial"] = {"pass": False, "sent": False, "error": str(exc)}
        note["serial_ticks"] = len(old.states)
        for m in METHODS:
            note.setdefault(m, {"pass": False, "sent": False})
            note[m]["pass"] = bool(note[m]["pass"] and row["pull"] is None)
        row[key] = note


def trial(job):
    seed, axes, varied, out = job
    sim = HiddenServo(seed, axes, "load")
    r = sim.r
    t, raw = pickup(r.n, sim.read)
    twin = HiddenServo(seed, axes, "pull")
    pull, ref, alarm, _ = detect(r.n, twin.read)
    raw.update(pull=pull, pull_ref=ref)
    prefix = max(
        float(np.max(np.abs(x)))
        for x in (sim.states, sim.drive.q, twin.states, twin.drive.q)
    )
    row = {
        "seed": seed,
        "family": "varied" if varied else "terminal",
        "n": r.n,
        "axes": axes,
        "path": r.path.tolist(),
        "estimated": t,
        "event": sim.time,
        "pull": alarm,
        "prefix_max": prefix,
    }
    if prefix >= CORE:
        row["error"] = "prefix outside common region"
    elif "b" in raw and sim.start is not None:
        try:
            approach = np.asarray([sim.states[sim.time - j] for j in (0, 19, 38)])
            gears, goal, delta, turn = draw(r, approach, seed, varied)
            raw.update(approach=approach, target=goal, delta=delta, turn=turn)
            for k, g in zip(("slow", "fast"), gears, strict=True):
                raw[k + "_law"] = np.stack([g.ports, g.offset, g.width, g.amplitude])
                if varied:
                    raw[k + "_second"] = np.stack(
                        [g.second.offset, g.second.width, g.second.amplitude]
                    )
            j = int(r.path[-1])
            row.update(
                port=j,
                target=float(goal[j]),
                distance=float(np.linalg.norm(delta) * 1000),
            )
            if not varied:
                lower = bound(r, goal, gears, 0)
                row.update(
                    lower=lower,
                    tube_lower=bound(r, goal, gears, TUBE),
                )
            case = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
            row["order"] = case.o.tolist()
            item = prefer(proposals(case, Request(case.approach, delta, turn)))
            if item is None:
                raise ValueError("no pose fit")
            item = plan(case, item, delta, turn)
            row.update(
                ideal=assess(r, goal, [item.q]),
                true_ratio=float(r.mass / sim.kp[min(r.path)]),
                fit_ratio=float(item.h.f.mass / case.gain[min(r.path)]),
                model=item.key,
                risk=item.risk,
                physical=item.physical,
                nominal=float(item.q[j]),
            )
            raw.update(
                initial=item.q,
                gain=case.gain,
                P=item.h.f.P,
                W=item.h.f.W,
                mass=item.h.f.mass,
            )
            paired(sim, case, item, gears, goal, raw, row)
        except ERRORS as exc:
            row["error"] = str(exc)
    else:
        row["error"] = "no pickup"
    for key in ("slow", "fast"):
        row.setdefault(key, {k: {"pass": False, "sent": False} for k in METHODS})
    np.savez(out / f"{seed}.npz", **raw)
    file = out / f"{seed}.json"
    file.with_suffix(".tmp").write_text(json.dumps(row, allow_nan=False))
    file.with_suffix(".tmp").replace(file)
    return (
        seed,
        row.get("error"),
        round(row.get("tube_lower", 0), 2),
        [
            (row[k]["active"].get("pass"), row[k]["serial"].get("pass"))
            for k in ("slow", "fast")
        ],
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    path = args.folder
    path.mkdir(parents=True, exist_ok=True)
    cases = cohort()
    work = [(*job, path) for job in cases if not (path / f"{job[0]}.json").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        for v in pool.map(trial, work):
            print(v, flush=True)
    rows = [json.loads((path / f"{job[0]}.json").read_text()) for job in cases]
    (path / "scores.json").write_text(
        json.dumps(rows, allow_nan=False, indent=2) + "\n"
    )
