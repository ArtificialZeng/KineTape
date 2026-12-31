"""Retrospective extremal analysis of the frozen paths. No second rollout."""

import json
from pathlib import Path
from statistics import median

import numpy as np

from orbit.approach import infer
from stranger.batch import dump

from .bounds import audit
from .motion import Loaded, fit, launch

DATA = Path(__file__).with_name("data")
MODES = ("free", "endpoint", "project")


def recover(p):
    body, _, tip, _ = infer(p)
    theta = fit(body, p["measurements"])
    u, free = launch(body, tip, theta, p["dock"], p["hold"], p["destination"])
    np.testing.assert_allclose(u, p["first"], atol=1e-7)
    solver = Loaded(
        body, tip, theta, p["dock"], p["hold"], p["first"], p["acceleration"]
    )
    return solver, free


def replay(row):
    out = {"seed": row["seed"]}
    with np.load(DATA / "packets" / f"{row['seed']}.npz", allow_pickle=False) as p:
        g = p["destination"]
        s, free = recover(p)
    for k in MODES:
        path, u, note = s.make(g, free, k)
        np.testing.assert_allclose(note["gap"], row[k]["gap"], atol=1e-7)
        out[k], _ = audit(s, path, u)
    return out


def span(x):
    return [min(x), median(x), max(x)]


def compare(rows, bounds):
    joint = list(zip(rows, bounds, strict=True))
    assert all(r["seed"] == b["seed"] for r, b in joint)
    out = {"attempts": len(rows), "pickup": sum(r["pickup"] for r in rows)}
    for key in (
        "mass",
        "remaining",
        "twin_hold_gap",
        "twin_acc_gap",
        "twin_delta",
        "docked_speed",
        "fit",
    ):
        out[key] = span([r[key] for r in rows if key in r])
    out["mass_error"] = span(
        [abs(r["mass"] - r["estimate"]) for r in rows if "estimate" in r]
    )
    for k in MODES:
        v = [r[k] for r in rows if k in r]
        w = [b[k] for b in bounds if k in b]
        out[k] = {
            "allowed": sum(e["allow"] for e in v),
            "allowed_bad": sum(e["allow"] and not e["both"] for e in v),
            "original": sum(e["passed"] for e in v),
            "both": sum(e["both"] for e in v),
            "pair_hold": span([max(e["hold"], e["twin"]["hold"]) for e in v]),
            "pair_effort": span([max(e["maximum"], e["twin"]["maximum"]) for e in v]),
            "width": span([e["width"] for e in v]),
            "sharp_original": sum(e["worst"] <= 0.055 for e in w),
            "sharp_minimax": sum(
                e["radius"] <= 0.055 and e["mid_peak"] <= 350 for e in w
            ),
            "worst": span([e["worst"] for e in w]),
            "radius": span([e["radius"] for e in w]),
            "unseen": max(e["unseen"] for e in w),
            "denied_necessary": [
                r["seed"]
                for r, b in joint
                if k in b and not r[k]["allow"] and b[k]["radius"] > 0.055
            ],
            "denied_conservative": [
                r["seed"]
                for r, b in joint
                if k in b and not r[k]["allow"] and b[k]["worst"] <= 0.055
            ],
        }
    return out


if __name__ == "__main__":
    rows = [json.loads(s) for s in (DATA / "results.jsonl").read_text().splitlines()]
    records = []
    with (DATA / "bounds.jsonl").open("w") as f:
        for r in rows:
            b = replay(r) if "project" in r else {"seed": r["seed"]}
            records.append(b)
            print(dump(b), file=f, flush=True)
    (DATA / "summary.json").write_text(
        json.dumps(compare(rows, records), indent=2) + "\n"
    )
