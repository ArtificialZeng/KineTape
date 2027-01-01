"""Blind trial and matched scoring forks. The controller is in policy.py."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from plumb.policy import smooth
from plumb.tree import infer, related, sequence
from tare.blind import HiddenServo
from tare.policy import execute
from tare.proprio import detect
from tare.score import assess
from tare.sense import wave

from .policy import build, decide, decode, observe

TRIALS = [(480610 + i, 6 + i % 5) for i in range(30)]
FIT_ERRORS = (ValueError, np.linalg.LinAlgError, FloatingPointError)


def controls(A, B):
    mask = (B.mass - A.mass).diagonal() > 0.00012
    ids = np.flatnonzero(mask)
    D = np.stack([A.derivative, B.derivative])
    orders = {"dp": list(map(int, sequence(tuple(ids), (), D, mask)))}
    for name, t in [("tree", 1.0e-5), ("threshold", 1.0e-4)]:
        try:
            parent = infer(A, B, mask, threshold=t)[0]
            orders[name] = ids[np.argsort(related(parent).sum(axis=0)[ids])].tolist()
        except ValueError:
            orders[name] = []
    return orders


def ratios(r):
    m = r.empty
    out = {}
    for j in r.path:
        if r.kind[j] == 1:
            dof = np.flatnonzero(r.map[:, j])[0]
            body = m.dof_bodyid[dof]
            out[str(j)] = float(m.body_subtreemass[body] / r.mass)
    return out


def evaluate(s, model, o, goal, initial, raw, label):
    try:
        if len(o) < 6:
            raise ValueError("insufficient order")
        p = build(*model, np.array(o), goal)
        run = s.fork()
        log = {}
        q, last, row = decide(p, run.read, log)
        # Only the evaluator continues a declined trial.
        log["obs"] = execute(len(q), run.read, initial if last is None else last, q)
        log.update(q=q, commands=np.array(run.commands), states=np.array(run.states))
        row["forced"] = assess(run, run.states[-200:])
        raw.update({f"{label}_{k}": v for k, v in log.items()})
        return row
    except FIT_ERRORS as e:
        return {"error": str(e), "commit": False, "stop": "error"}


def trial(job):
    seed, axes, path = job
    s = HiddenServo(seed, axes, "load")
    r = s.r
    a, u, t, _ = detect(r.n, s.read)
    twin = HiddenServo(seed, axes, "pull")
    aa, uu, tt, _ = detect(r.n, twin.read)
    row = {
        "seed": seed,
        "axes": axes,
        "ports": r.n,
        "height": r.goal,
        "event": s.time,
        "estimated": t,
        "alarm": len(a) if t is not None else None,
        "pull": tt,
        "path": r.path.tolist(),
        "ratios": ratios(r),
    }
    raw = {"a": a, "u": u, "pull": aa, "pull_ref": uu}
    if t is not None and t >= 1770:
        bridge_ref = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        v = wave(r.n)[:1770]
        bridge = s.read(bridge_ref)
        b = s.read(v)
        raw.update(
            v=v,
            b=b,
            bridge_ref=bridge_ref,
            bridge=bridge,
            start=s.start,
            velocity=s.velocity,
        )
        try:
            goal = (*a[t], r.goal)
            model = observe(a[:1770], b, u[:1770], v)
            A, B, k = model
            raw.update(
                gain=k,
                D=np.stack([A.derivative, B.derivative]),
                M=np.stack([A.mass, B.mass]),
                K=np.stack([A.stiffness, B.stiffness]),
                T=np.stack([A.static, B.static]),
            )
            final, info = decode(A, B)
            row.update(info, order=final.tolist())
            row["new"] = evaluate(s, model, final, goal, b[-1, 0], raw, "new")
            row.update(controls(A, B))
            row["same"] = row["tree"] == row["order"]
            row["old"] = (
                row["new"].copy()
                if row["same"]
                else evaluate(s, model, row["tree"], goal, b[-1, 0], raw, "old")
            )
        except FIT_ERRORS as e:
            row["error"] = str(e)
    for label in ("new", "old"):
        d = row.setdefault(label, {"commit": False, "stop": "error"})
        d["pass"] = bool(d["commit"] and d["forced"]["ok"] and tt is None)
    np.savez(path / f"{seed}.npz", **raw)
    dest = path / f"{seed}.json"
    dest.with_suffix(".tmp").write_text(json.dumps(row, allow_nan=False))
    dest.with_suffix(".tmp").replace(dest)
    return [
        seed,
        row["old"]["pass"],
        row["new"]["pass"],
        row.get("order") == row["path"],
        row.get("error"),
    ]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=2)
    args = ap.parse_args()
    path = args.folder
    path.mkdir(parents=True, exist_ok=True)
    jobs = [(s, n, path) for s, n in TRIALS if not (path / f"{s}.json").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        for line in pool.map(trial, jobs):
            print(*line, flush=True)
    rows = [json.loads((path / f"{s}.json").read_text()) for s, _ in TRIALS]
    (path / "scores.json").write_text(
        json.dumps(rows, indent=2, allow_nan=False) + "\n"
    )
