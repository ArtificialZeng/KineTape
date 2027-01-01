"""Fork the same noisy transport after its first loaded observation window."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from plumb.policy import smooth
from tare.blind import HiddenServo
from tare.policy import execute
from tare.proprio import detect
from tare.score import assess, objective
from tare.sense import wave

from .design import identify, proposal, verdict, visit

TRIALS = [(369700 + i, 6 + i % 5) for i in range(20)]


def finish(s, q, start, name, raw):
    run = s.fork()
    obs = execute(len(q), run.read, start, q)
    raw[name + "_states"] = np.asarray(run.states)
    raw[name + "_end_obs"] = obs
    raw[name + "_end_ref"] = np.asarray(run.commands)
    raw[name + "_q"] = q
    return assess(run, run.states[-200:])


def compare(s, p, index, name, way, raw):
    run = s.fork()
    q, h, gate, ref, log, pt, expected, surprise = visit(p, way[index], run.read)
    raw.update(
        {
            name + "_" + k: v
            for k, v in {
                "ref": ref,
                "obs": log,
                "center": pt.q,
                "delta": pt.delta,
                "std": pt.std,
                "prediction": expected,
                "waypoint_states": np.array(run.states),
                "C": h.C,
                "x": h.x,
            }.items()
        }
    )
    # Use the same measured center for both predictions.
    o = p.model.o
    linear = (p.B.derivative[np.ix_(o, o, o)] @ pt.q)[p.model.tri]
    raw[name + "_tangent"] = linear
    den = max(np.linalg.norm(pt.delta), 1.0e-12)
    station = run.drive.q.copy()
    z = run.r.pose(station)[0] - run.r.pose(run.start)[0]
    target = objective(run)[0] - run.r.pose(run.start)[0]
    progress = float((z @ target) / (target @ target))
    result = finish(run, q, log[-1, 0], name, raw)
    return {
        "index": int(index),
        "surprise": surprise,
        "forecast": float(np.linalg.norm(pt.delta - expected) / den),
        "tangent": float(np.linalg.norm(pt.delta - linear) / den),
        "gate": gate,
        "progress": progress,
        "result": result,
        "change": float(np.linalg.norm(q - p.q)),
        "commit": bool(gate["pass_gate"] and surprise <= 4.0),
    }


def trial(seed, n, path):
    raw = {}
    row = {"seed": seed, "axes": n}
    s = HiddenServo(seed, n, "load")
    r = s.r
    a, u, t, _ = detect(r.n, s.read)
    twin = HiddenServo(seed, n, "pull")
    aa, uu, tt, _ = detect(r.n, twin.read)
    raw.update(a=a, u=u, pull=aa, pull_ref=uu)
    row.update(
        event=s.time,
        estimated=t,
        pull=tt,
        alarm=len(a) if t is not None else None,
        ports=r.n,
        height=r.goal,
    )
    if t is not None and t >= 1770 and s.start is not None:
        raw["bridge_ref"] = (1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0]
        raw["bridge"] = s.read(raw["bridge_ref"])
        v = wave(r.n)[:1770]
        b = s.read(v)
        raw.update(v=v, b=b, start=s.start, velocity=s.velocity)
        try:
            p = identify(a[:1770], b, u[:1770], v, a[t, 0], a[t, 1], r.goal)
            choices, risk = proposal(p)
            best = int(np.argmin(risk))
            h = p.estimate
            first_gate = verdict(p, h, p.q)
            row.update(
                risk=risk,
                gate=first_gate,
                exact_tree=bool(np.array_equal(p.parent, r.parent)),
                exact_order=bool(np.array_equal(p.model.o, r.path)),
                support=bool(set(p.model.o) == set(r.path)),
            )
            raw.update(
                anchor=h.x,
                C=h.C,
                choices=choices,
                parent=p.parent,
                order=p.model.o,
                gain=p.gain,
            )
            row["initial"] = finish(s, p.original, b[-1, 0], "initial", raw)
            row["home"] = finish(s, p.q, b[-1, 0], "home", raw)
            row["chosen"] = compare(s, p, best, "chosen", choices, raw)
            row["fixed"] = (
                compare(s, p, 0, "fixed", choices, raw)
                if best
                else row["chosen"].copy()
            )
            name = "home" if first_gate["pass_gate"] else "chosen"
            row["stop"] = name
            row["commit"] = bool(name == "home" or row["chosen"]["commit"])
            row["outcome"] = row["home"] if name == "home" else row["chosen"]["result"]
        except (ValueError, np.linalg.LinAlgError, FloatingPointError) as error:
            row["error"] = str(error)
    row.setdefault("commit", False)
    row["passed"] = bool(row["commit"] and row["outcome"]["ok"] and tt is None)
    np.savez_compressed(path / f"{seed}.npz", **raw)
    return row


def run(job):
    return trial(*job)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    path = args.folder
    path.mkdir(exist_ok=True, parents=True)
    jobs = [(*case, path) for case in TRIALS if not (path / f"{case[0]}.json").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        for r in pool.map(run, jobs):
            text = json.dumps(r, allow_nan=False)
            out = path / f"{r['seed']}.json"
            out.with_suffix(".tmp").write_text(text)
            out.with_suffix(".tmp").replace(out)
            print(r["seed"], r.get("stop"), r["passed"], r.get("error"), flush=True)
    rows = [json.loads((path / f"{s}.json").read_text()) for s, _ in TRIALS]
    (path / "scores.json").write_text(
        json.dumps(rows, indent=2, allow_nan=False) + "\n"
    )
