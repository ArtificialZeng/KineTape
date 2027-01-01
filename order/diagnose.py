"""After scoring only. Diagnose missed tasks and reuse matched ranking controls."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from plumb.algebra import Frame
from plumb.infer import Jet
from tare.blind import HiddenServo
from tare.goal import command
from tare.score import assess

from .fork import restore
from .study import TRIALS, evaluate


def perfect(row, x):
    s = HiddenServo(row["seed"], row["axes"], "load")
    s.r.goal = row["height"]
    s.start = x["start"]
    s.velocity = x["velocity"]
    r = s.r
    o = r.path
    W = r.W[o]
    P = r.V[o] + np.cross(W, r.home)
    f = Frame(W, P, np.array([0.0, 0.0, 1.0]), None, r.mass, o, 0, 0, 0, None)
    q = command(f, s.start, s.velocity, r.goal)
    sixth = None
    if "M" in x:
        G = x["M"][1] - x["M"][0]
        sixth = float(np.linalg.eigvalsh(G[np.ix_(o, o)])[-6])
    return {
        "exact_geometry_ik": assess(s, [q]),
        "count_at_limit": int(sum(abs(q[o]) > 0.4999)),
        "sixth": sixth,
        "peak": float(abs(q[o]).max()),
    }


def compare(row, x, out):
    result = {"seed": row["seed"]}
    if not row["new"]["pass"]:
        result["diagnosis"] = perfect(row, x)
    done = {
        tuple(row["tree"]): ("old", row["old"]),
        tuple(row["order"]): ("new", row["new"]),
    }
    extra = {}
    for key in ["threshold", "dp", "peel"]:
        o = tuple(row[key])
        if o not in done:
            A, B = [
                Jet(x["T"][i], x["K"][i], x["M"][i], x["D"][i], None) for i in range(2)
            ]
            goal = (*x["a"][row["estimated"]], row["height"])
            s = restore(row, x)
            d = evaluate(s, (A, B, x["gain"]), o, goal, x["b"][-1, 0], extra, key)
            d["pass"] = bool(d["commit"] and d["forced"]["ok"] and row["pull"] is None)
            result[key + "_run"] = d
            done[o] = (key, d)
        source, d = done[o]
        result[key] = {"source": source, "pass": d["pass"], "commit": d["commit"]}
    if extra:
        np.savez(out / f"{row['seed']}.npz", **extra)
    return result


def run(folder, out, wait):
    out.mkdir(exist_ok=True, parents=True)
    pending = [s for s, _ in TRIALS if not (out / f"{s}.json").exists()]
    while pending:
        ready = [s for s in pending if (folder / f"{s}.json").exists()]
        if not ready:
            if not wait:
                raise FileNotFoundError(pending[0])
            time.sleep(15)
        for seed in ready:
            row = json.loads((folder / f"{seed}.json").read_text())
            with np.load(folder / f"{seed}.npz") as raw:
                info = compare(row, raw, out)
            if "diagnosis" in info:
                print(seed, info["diagnosis"], flush=True)
            dest = out / f"{seed}.json"
            dest.with_suffix(".tmp").write_text(json.dumps(info, allow_nan=False))
            dest.with_suffix(".tmp").replace(dest)
            pending.remove(seed)
    rows = [json.loads((out / f"{s}.json").read_text()) for s, _ in TRIALS]
    (out / "controls.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--wait", action="store_true")
    args = ap.parse_args()
    run(args.folder, args.out, args.wait)
