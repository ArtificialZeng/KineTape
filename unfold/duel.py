"""Independent follow-up for the known-pose task. Reuse all common decisions."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from tare.blind import HiddenServo
from tare.policy import execute
from tare.proprio import detect

from .agent import ERRORS, pickup, prepare
from .contest import choose, prefer, proposals
from .rig import assess, machine, request
from .task import Request

TRIALS = list(range(901600, 901672))


def finish(s, result, initial, qstar, raw, tag, pull):
    if result is None:
        return {"pass": False, "error": "no fit"}
    run = s.fork()
    log = execute(run.r.n, run.read, initial, result.q)
    score = assess(run.r, qstar, run.states[-200:])
    raw.update(
        {
            tag + "_q": result.q,
            tag + "_commands": run.commands,
            tag + "_states": run.states,
            tag + "_obs": log,
        }
    )
    return {
        **result.record(),
        "forced": score,
        "pass": bool(result.accepted and score["ok"] and pull is None),
    }


def trial(job):
    seed, out = job
    aligned = seed % 2 == 0

    def plant(mode):
        return machine(seed, mode) if aligned else HiddenServo(seed, 6, mode)

    s = plant("load")
    t, raw = pickup(s.r.n, s.read)
    a, u, tt, _ = detect(s.r.n, plant("pull").read)
    raw.update(pull=a, pull_ref=u)
    row = {
        "seed": seed,
        "event": s.time,
        "estimated": t,
        "pull": tt,
        "family": "aligned" if aligned else "natural",
        "path": s.r.path.tolist(),
    }
    if "b" in raw and s.start is not None:
        try:
            p = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
            approach = np.asarray([s.states[s.time - j] for j in (0, 19, 38)])
            delta, turn, qstar = request(s.r, approach, seed)
            task = Request(p.approach, delta, turn)
            items = proposals(p, task)
            row.update(order=p.o.tolist())
            raw.update(approach=approach, delta=delta, turn=turn, qstar=qstar)
            shared = {}

            def baseline(key, item):
                if item is not None and item.key in shared:
                    ref = shared[item.key]
                    return {**row[ref], "source": ref}
                if item is not None:
                    shared[item.key] = key
                return finish(s, item, p.last, qstar, raw, key, tt)

            full = next((v for v in items if v.key == "six"), None)
            five = next((v for v in items if v.key == "five"), None)
            row["legacy"] = baseline("legacy", full)
            row["switch"] = baseline("switch", five or full)
            row["simple"] = baseline(
                "simple", prefer([v for v in items if v.key != "signed"])
            )
            row["home"] = baseline("home", prefer(items))
            run = s.fork()

            def read(ref):
                y = run.read(ref)
                raw.update(visit_ref=ref, visit_obs=y)
                return y

            best, anchor, log = choose(p, task, items, read)
            row.update(log)
            row["active"] = (
                baseline("active", best)
                if log["stop"] == "direct"
                else finish(run, best, anchor, qstar, raw, "active", tt)
            )
        except ERRORS as exc:
            row["error"] = str(exc)
    for key in ("legacy", "switch", "simple", "home", "active"):
        row.setdefault(key, {"pass": False, "error": "unavailable"})
    np.savez(out / f"{seed}.npz", **raw)
    dest = out / f"{seed}.json"
    dest.with_suffix(".tmp").write_text(json.dumps(row, allow_nan=False))
    dest.with_suffix(".tmp").replace(dest)
    return [seed, row.get("stop"), row["active"]["pass"], row.get("error")]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    path = args.folder
    path.mkdir(parents=True, exist_ok=True)
    jobs = [(s, path) for s in TRIALS if not (path / f"{s}.json").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(trial, jobs):
            print(*result, flush=True)
    rows = [json.loads((path / f"{s}.json").read_text()) for s in TRIALS]
    (path / "duel.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
