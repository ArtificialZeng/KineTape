"""Downsample physical paths for the page and expose the retained hypotheses."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from tare.blind import HiddenServo
from tare.score import objective

from .robust import completions
from .study import TRIALS


def extract(row, s, raw, folder):
    if "new_W" not in raw:
        return {}
    seed = row["seed"]
    rig = HiddenServo(seed, row["axes"], "load")
    rig.start, rig.velocity = raw["start"], raw["velocity"]
    base = rig.r.pose(rig.start)[0]
    point = objective(rig)[0]

    def xyz(p):
        return np.round((p - base) * 1000, 4).tolist()

    def sample(states):
        return [xyz(rig.r.pose(states[i])[0]) for i in [*range(0, 1500, 20), 1499]]

    o = np.array(row["order"])
    paths = []
    if s["stop"] != "overflow":
        D = np.max(abs(raw["D"]), axis=0)[np.ix_(o, o, o)]
        paths = [
            o[list(p)].tolist() for p in completions(D, list(range(len(o))), s["eps"])
        ]
        assert len(paths) == s["orders"]
    info = {
        "target": xyz(point),
        "paths": paths,
        "q": raw["new_reference"][o].tolist(),
        "primary": sample(raw["new_states"][-1500:]),
    }
    if s.get("source") == "fork":
        with np.load(folder / f"{seed}.npz") as x:
            info["second"] = sample(x["states"])
    return info


def run(folder, stress, out, wait):
    out.mkdir(parents=True, exist_ok=True)
    pending = [s for s, _ in TRIALS if not (out / f"{s}.json").exists()]
    while pending:
        ready = [s for s in pending if (stress / f"{s}.json").exists()]
        if not ready:
            if not wait:
                raise FileNotFoundError(pending[0])
            time.sleep(15)
        for seed in ready:
            row = json.loads((folder / f"{seed}.json").read_text())
            s = json.loads((stress / f"{seed}.json").read_text())[0]
            with np.load(folder / f"{seed}.npz") as raw:
                info = extract(row, s, raw, stress)
            dest = out / f"{seed}.json"
            dest.with_suffix(".tmp").write_text(json.dumps(info, allow_nan=False))
            dest.with_suffix(".tmp").replace(dest)
            pending.remove(seed)
    rows = [json.loads((out / f"{s}.json").read_text()) for s, _ in TRIALS]
    (out / "traces.json").write_text(json.dumps(rows, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("stress", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--wait", action="store_true")
    args = ap.parse_args()
    run(args.folder, args.stress, args.out, args.wait)
