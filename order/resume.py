"""Finish interrupted boundary scores from the original saved arrays only."""

import argparse
import json
from pathlib import Path

import numpy as np

from tare.blind import HiddenServo
from tare.proprio import detect
from tare.score import assess

from .boundary import classify
from .diagnose import perfect
from .limits import oracle
from .policy import build, decide, decode, observe


def stored(commands, readings):
    offset = 0

    def read(ref):
        nonlocal offset
        a = offset
        offset += len(ref)
        np.testing.assert_allclose(ref, commands[a:offset], atol=1e-11)
        return readings[a:offset]

    return read


def finish(out, seed, x):
    s = HiddenServo(seed, 6, "load")
    r = s.r
    r.goal = 0.032 + (r.goal - 0.022) * (8 / 3)
    a, u, t, _ = detect(r.n, stored(x["u"], x["a"]))
    _, _, tt, _ = detect(r.n, stored(x["pull_ref"], x["pull"]))
    A, B, k = observe(a[:1770], x["b"], u[:1770], x["v"])
    o, _ = decode(A, B)
    p = build(A, B, k, o, (*a[t], r.goal))
    decision, counts = classify(p)
    assert decision == "excluded"
    q, _, d = decide(p, stored(x["intermediate_ref"], x["intermediate_obs"]), {})
    np.testing.assert_allclose(q, x["q"], atol=1e-10)
    s.start, s.velocity = x["start"], x["velocity"]
    result = assess(s, x["states"][-200:])
    row = {
        "seed": seed,
        "axes": 6,
        "height": r.goal,
        "event": s.time,
        "estimated": t,
        "pull": tt,
        "path": r.path.tolist(),
        "order": o.tolist(),
        "decision": decision,
        "estimated_boxes": counts,
        "commit": False,
        "baseline": d,
        "forced": result,
        "baseline_pass": bool(d["commit"] and result["ok"] and tt is None),
        "pass": False,
    }
    row["oracle_boxes"] = oracle(out, row)
    row["diagnosis"] = perfect(row, x)
    return row


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    out = ap.parse_args().folder
    for file in sorted(out.glob("52*.npz")):
        dest = file.with_suffix(".json")
        if dest.exists():
            continue
        with np.load(file) as x:
            row = finish(out, int(file.stem), x)
        dest.write_text(json.dumps(row, allow_nan=False))
        print(row["seed"], row["decision"], flush=True)
