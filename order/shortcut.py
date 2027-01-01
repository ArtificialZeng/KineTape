"""Retrospective comparison with two local tests and forced immediate delivery."""

import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from tare.goal import ANGLE, TOL, error
from tare.policy import execute
from tare.score import assess

from .fork import restore
from .report import read


def local(row, x):
    o = np.array(row["order"])
    f = SimpleNamespace(order=o, W=x["W"], P=x["P"], up=x["up"])
    q = x["reference"]
    e = error(f, q, *x["a"][row["estimated"]], row["height"])
    peak = float(np.max(abs(q[o])))
    return {
        "seed": row["seed"],
        "decision": row["decision"],
        "pass": row["pass"],
        "peak": peak,
        "saturated": peak >= 0.4999,
        "miss": bool(np.linalg.norm(e[:3]) > TOL or np.linalg.norm(e[3:]) > ANGLE),
        "mm": float(1000 * np.linalg.norm(e[:3])),
        "deg": float(np.rad2deg(np.linalg.norm(e[3:]))),
    }


def forced(row, x, path):
    log = {k: x[k] for k in ["a", "start", "velocity", "bridge", "b", "v"]}
    for k in ["states", "intermediate_obs", "commands"]:
        log["new_" + k] = x[k]
    run = restore({"new": row["baseline"], **row}, log)
    run.r.goal = row["height"]
    q = x["reference"]
    obs = execute(len(q), run.read, x["b"][-1, 0], q)
    np.savez(
        path / f"{row['seed']}.npz",
        q=q,
        obs=obs,
        states=run.states,
        commands=run.commands,
    )
    return assess(run, run.states[-200:])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("out", type=Path)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    for r in read("boundary"):
        if r["decision"] not in ("visit", "excluded"):
            continue
        with np.load(args.folder / f"{r['seed']}.npz") as x:
            z = local(r, x)
            if r["decision"] == "visit":
                z["immediate"] = forced(r, x, args.out)
            rows.append(z)
    print(json.dumps(rows, indent=2))
