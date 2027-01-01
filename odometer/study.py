"""Paired forward evaluation. Only this module knows the body or either transmission."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from tare.blind import HiddenServo
from tare.policy import execute
from tare.proprio import detect
from unfold.agent import ERRORS, pickup, prepare
from unfold.contest import prefer, proposals
from unfold.rig import assess
from unfold.task import Request

from .policy import accept, carry
from .rig import bound, draw, experiment, fork
from .stop import CORE, EPS, Integral

TUBE = 0.0004
METHODS = ("active", "frozen", "swapped", "direct", "diagonal", "quiet")


def cohort():
    # Only mechanical attributes enter the first cohort's sampling rule.
    return [(seed, 6, False) for seed in draw(1208300, 48)] + [
        (1254200 + i, 6 + i % 3, True) for i in range(24)
    ]


def finish(run, goal, q, last, gear, raw, tag, allowed=True, save=False):
    """Control law is shared, including the final integral position correction."""
    if q is None or not np.all(np.isfinite(q)) or np.max(np.abs(q)) > 0.5:
        return {"pass": False, "sent": False, "error": "unavailable or outside box"}
    trial = fork(run, gear)
    obs = execute(trial.r.n, trial.read, last, q)
    held = np.array(trial.states[-200:])
    result = assess(run.r, goal, gear.image(held))
    tube = float(np.max(abs(held - q)))
    physical = bool(result["ok"] and tube <= TUBE and np.max(abs(held)) <= 0.5)
    raw[tag + "_hold"] = held
    raw[tag + "_end"] = q
    if save:
        raw[tag + "_final"] = obs
        raw[tag + "_cmd"] = np.array(trial.commands)
    return dict(
        result,
        tube=tube,
        physical=physical,
        sent=bool(allowed),
        **{"pass": bool(allowed and physical)},
    )


def diagnostic(case, item, q, steps, gear):
    """Check every accepted quadrature knot, including weak witnesses."""
    alt = item.q.copy()
    logs = {}
    for i, trace in steps.items():
        est = Integral()
        values = []
        last = CORE
        port = np.flatnonzero(gear.ports == i)
        for line in trace:
            x, d, diag = line[1], line[2], line[-1]
            if x <= last:
                continue
            last = x
            true = gear.at(x)[1][port[0]] if len(port) else 1.0
            values.append(float(abs(np.clip(d, 0.5, 1.5) - true)))
            est.update(x, float(np.clip(diag, 0.5, 1.5)))
        # Local extrapolation from the uncorrected self-inertia fit on the active history.
        alt[i] = np.sign(item.q[i]) * (est.x + (abs(item.q[i]) - est.y) / est.d)
        diff = abs(gear.image(q)[i] - item.q[i])
        err = trace[-1, 6] + trace[-1, 7]
        logs[str(i)] = {
            "n": len(values),
            "over": sum(e > EPS for e in values),
            "max": max(values, default=0.0),
            "err": float(diff),
            "budget": float(err),
            "inside": bool(diff <= err),
            "ticks": int(trace[-1, 0]),
            "tail": float(trace[-1, 6] * trace[-1, 8]),
            "first": float(trace[0, 6] * trace[0, 8]),
            "cross": float(
                np.linalg.norm(case.B.mass[i, case.o[list(case.o).index(i) + 1 :]])
            ),
        }
    return logs, alt


def movement(sim, gear, case, item, raw, prefix, ripple):
    run = fork(sim, gear)
    chunks = []

    def read(ref):
        response = run.read(ref)
        chunks.append(response)
        return response

    try:
        q, steps, last = carry(case, item, read, ripple)
    except ERRORS as exc:
        return run, None, None, None, {"error": str(exc), "ticks": len(run.states)}
    finally:
        if chunks:
            raw[prefix + "_obs"] = np.concatenate(chunks)
            raw[prefix + "_ref"] = np.array(run.commands)
    for k, trace in steps.items():
        raw[prefix + "_trace_" + str(k)] = trace
    checks, alt = diagnostic(case, item, q, steps, gear)
    return (
        run,
        q,
        last,
        alt,
        {"ticks": len(run.states), "axes": checks, "ready": accept(item, q, steps)},
    )


def paired(sim, case, item, gears, goal, j, raw, pair):
    # Both policies choose independently before any cross-world handoff.
    runs = [
        movement(sim, g, case, item, raw, key, 0.0018)
        for key, g in zip(("slow", "fast"), gears, strict=True)
    ]
    for index, (key, g) in enumerate(zip(("slow", "fast"), gears, strict=True)):
        run, q, last, diag, note = runs[index]
        other = runs[1 - index][1]
        if q is not None:
            note["end"] = float(q[j])
            note["joint_error"] = float(1000 * (g.image(q)[j] - item.q[j]))
            note["active"] = finish(
                run, goal, q, last, g, raw, key + "_active", note["ready"], True
            )
            # All three controls receive the same motion and the same initial tracking state.
            for k, u in (("frozen", item.q), ("swapped", other), ("diagonal", diag)):
                note[k] = finish(run, goal, u, last, g, raw, key + "_" + k)
        note["direct"] = finish(sim, goal, item.q, case.last, g, raw, key + "_direct")
        quiet, v, anchor, _, info = movement(
            sim, g, case, item, raw, key + "_quiet", 0.0
        )
        note["quiet_ticks"] = info["ticks"]
        note["quiet"] = finish(
            quiet, goal, v, anchor, g, raw, key + "_quiet", info.get("ready", False)
        )
        if "error" in info:
            note["quiet"]["reason"] = info["error"]
        for k in METHODS:
            note.setdefault(k, {"pass": False, "sent": False})
            note[k]["pass"] = bool(note[k]["pass"] and pair["pull"] is None)
        note["threshold"] = bool(
            note["direct"]["pass"] and item.physical and item.risk <= 1.25
        )
        pair[key] = note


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
        "family": "varied" if varied else "three",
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
            gears, goal, delta, turn, j = experiment(r, approach, seed, varied)
            raw.update(approach=approach, target=goal, delta=delta, turn=turn)
            for k, g in zip(("slow", "fast"), gears, strict=True):
                raw[k + "_law"] = np.stack([g.ports, g.offset, g.width, g.amplitude])
                if varied:
                    raw[k + "_second"] = np.stack(
                        [g.second.offset, g.second.width, g.second.amplitude]
                    )
            row.update(
                port=j,
                target=float(goal[j]),
                distance=float(np.linalg.norm(delta) * 1000),
            )
            if not varied:
                lower = bound(r, goal, gears)
                lip = np.linalg.norm(r.W[j]) * 1.5
                row.update(
                    lower=lower,
                    tube_lower=float(max(0, lower - np.rad2deg(lip * TUBE))),
                )
            case = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
            row["order"] = case.o.tolist()
            item = prefer(proposals(case, Request(case.approach, delta, turn)))
            if item is None:
                raise ValueError("no pose fit")
            row.update(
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
            paired(sim, case, item, gears, goal, j, raw, row)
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
            (row[k]["active"].get("pass"), row[k]["quiet"].get("pass"))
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
