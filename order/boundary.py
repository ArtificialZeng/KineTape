"""Third decision at the edge of reach. Only the evaluator continues exclusions."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from keel.design import verdict
from plumb.policy import smooth
from tare.blind import HiddenServo
from tare.goal import target
from tare.policy import execute
from tare.proprio import detect
from tare.score import assess
from tare.sense import wave

from .diagnose import perfect
from .limits import oracle
from .policy import build, decide, decode, observe
from .reach import search
from .study import FIT_ERRORS


def classify(p):
    if verdict(p, p.estimate, p.q)["pass_gate"]:
        return "home", []
    f = p.estimate.f
    counts = search(f.W, f.P, *target(f, *p.goal), cap=1024)
    return ("visit" if counts[-1][1] else "excluded"), counts


def trial(job):
    seed, out = job
    s = HiddenServo(seed, 6, "load")
    r = s.r
    r.goal = 0.032 + (r.goal - 0.022) * (8.0 / 3)
    a, u, t, _ = detect(r.n, s.read)
    twin = HiddenServo(seed, 6, "pull")
    aa, uu, tt, _ = detect(r.n, twin.read)
    row = {
        "seed": seed,
        "axes": 6,
        "height": r.goal,
        "event": s.time,
        "estimated": t,
        "pull": tt,
        "path": r.path.tolist(),
        "decision": "unknown",
        "commit": False,
        "baseline_pass": False,
    }
    raw = {"a": a, "u": u, "pull": aa, "pull_ref": uu}
    if t is not None and t >= 1770:
        bridge_ref = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        bridge = s.read(bridge_ref)
        v = wave(r.n)[:1770]
        b = s.read(v)
        raw.update(
            bridge_ref=bridge_ref,
            bridge=bridge,
            b=b,
            v=v,
            start=s.start,
            velocity=s.velocity,
        )
        try:
            A, B, k = observe(a[:1770], b, u[:1770], v)
            o, _ = decode(A, B)
            row["order"] = o.tolist()
            p = build(A, B, k, o, (*a[t], r.goal))
            decision, counts = classify(p)
            row.update(decision=decision, estimated_boxes=counts)
            # For 'excluded' the actual policy ends here. Everything below is evaluation.
            run = s.fork()
            q, last, d = decide(p, run.read, raw)
            assert (d["stop"] == "home") == (decision == "home")
            raw["obs"] = execute(r.n, run.read, b[-1, 0] if last is None else last, q)
            raw.update(q=q, states=run.states, commands=run.commands, gain=k)
            result = assess(run, run.states[-200:])
            row.update(
                baseline=d,
                forced=result,
                baseline_pass=bool(d["commit"] and result["ok"] and tt is None),
                commit=bool(d["commit"] and decision != "excluded"),
            )
        except FIT_ERRORS as e:
            row["error"] = str(e)
    row["pass"] = row["baseline_pass"] and row["decision"] != "excluded"
    np.savez(out / f"{seed}.npz", **raw)
    if row["decision"] == "excluded":
        row["oracle_boxes"] = oracle(out, row)
        row["diagnosis"] = perfect(row, raw)
    (out / f"{seed}.json").write_text(json.dumps(row, allow_nan=False))
    return row


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=2)
    args = ap.parse_args()
    out = args.folder
    out.mkdir(parents=True, exist_ok=True)
    seeds = range(520300, 520336)
    pending = [(s, out) for s in seeds if not (out / f"{s}.json").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        for r in pool.map(trial, pending):
            print(r["seed"], r["decision"], r["pass"], r.get("error"), flush=True)
    rows = [json.loads((out / f"{s}.json").read_text()) for s in seeds]
    (out / "boundary.json").write_text(
        json.dumps(rows, indent=2, allow_nan=False) + "\n"
    )
