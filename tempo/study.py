"""Run the frozen hidden-mechanism challenge and audit each inference privately."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .airframe import Airframe
from .control import run
from .model import CENTER, REST, distance

HERE = Path(__file__).parent
ARMS = {
    "late": ("late", "infer"),
    "pairs": ("late", "search"),
    "scale": ("late", "scale"),
    "cross": ("cross", "infer"),
    "clock": ("clock", "infer"),
    "clock_pairs": ("clock", "search"),
    "clean": ("clean", "infer"),
}


def arm(f, seed, scenario):
    if scenario == "clean":
        return
    rng = np.random.default_rng(179154 + seed)
    if scenario == "clock":
        lost = rng.choice(np.arange(1, f.n), size=f.n - 3, replace=False)
        f.cuts[0] = rng.uniform(0.05, 1.58)
        f.cuts[lost] = rng.uniform(0.5, 45.0, len(lost))
        return

    def before(plant, word, kind):
        if np.isfinite(plant.cuts).sum() >= plant.n - 2:
            return
        ports = sorted({j for j, _ in word})
        if not np.isinf(plant.cuts[ports]).all():
            return
        if kind == "turn":
            if scenario == "cross":
                where = [k for k, p in enumerate(word) if p[0] == ports[-1]]
                h = where[rng.integers(len(where))]
            elif np.isfinite(plant.cuts).sum() == plant.n - 3:
                h = len(word) - 1
            else:
                h = int(rng.integers(len(word)))
        elif kind == "witness" and scenario == "cross":
            h = 0
        else:
            return
        j, x = word[h]
        origin = plant.now + sum(2 * CENTER + y + REST for _, y in word[:h])
        duration = 2 * CENTER + x
        if scenario == "late" and np.isfinite(plant.cuts).sum() == plant.n - 3:
            phase = duration - rng.uniform(0.001, 0.03)
        else:
            phase = duration * rng.uniform(0.08, 0.92)
        plant.cuts[j] = origin + phase

    f.armed = before


def audit(f, plan):
    ends = np.array([0.0, *f.frames])
    wrong = []
    disagreement = []
    live_tests = []
    arrivals = []
    trace = np.stack(f.trace)
    count = 0
    for e in plan["steps"]:
        if "reads" not in e:
            continue
        hi = f.readings[e["reads"] - 1][1]
        lo = f.readings[e["reads"] - 2][1] if e["reads"] > 1 else 0
        gone = set(np.flatnonzero(f.cuts <= ends[hi] + 1.0e-10))
        if e["kind"] == "learn" and not e["valid"] and e["port"] not in gone:
            wrong.append(e["port"])
        if e["kind"] == "witness":
            wrong.extend([j for j in e["discard"] if j not in gone])
            count += len(e["discard"])
        if e["kind"] != "turn":
            continue
        pair = set(e["pair"])
        if not pair & gone:
            live_tests.append([e["discrepancy"], e["limit"], e["prediction"]])
            if e["rejected"]:
                disagreement.append(e["pair"])
        # Per-attempt physical endpoint and time. Never fed to the policy.
        Q = Rotation.from_quat(trace[hi, 4:8], scalar_first=True).as_matrix()
        arrivals.append([lo, hi, float(np.rad2deg(distance(f.goal, Q)))])
    return {
        "false_discard": wrong,
        "false_rejection": disagreement,
        "intact": live_tests,
        "removed": count,
        "arrivals": arrivals,
    }


def execute(f, seed, scenario, policy, archive, name):
    arm(f, seed, scenario)
    info = run(f.goal, f.send, f.observe, policy, budget=4 * f.n - 2, n=f.n)
    result = f.summary()
    result.update(audit(f, info))
    result["log"] = info
    result["pass"] = result["success"] and info["status"] == "arrived"
    data = {
        "commands": f.cmd,
        "history": f.trace,
        "hold": f.hold,
        "cuts": f.cuts,
        "tags": [t for t, _, _ in f.readings],
        "points": [i for _, i, _ in f.readings],
        "observations": [Q for _, _, Q in f.readings],
    }
    for k, v in data.items():
        archive[name + "_" + k] = np.array(v)
    if name in ("late", "clock", "cross"):
        archive[name + "_samples"] = np.vstack([*f.samples, f.state[[0, 4, 5, 6, 7]]])
    return result


def case(args):
    seed, n, out = args
    record = {"seed": seed, "n": n}
    saved = {}
    for name, (scenario, policy) in ARMS.items():
        f = Airframe(seed, n)
        saved.update(f.z)
        try:
            record[name] = execute(f, seed, scenario, policy, saved, name)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            record[name] = {"pass": False, "invalid": str(exc)}
    np.savez_compressed(out / f"{seed}.npz", **saved)
    return record


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=1)
    a = p.parse_args()
    tasks = [(2420000 + n * 1000 + i, n, a.out) for i in range(24) for n in (4, 6, 8)]
    a.out.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for r in pool.map(case, tasks):
            rows.append(r)
            if len(rows) % 9 == 0:
                print(len(rows), flush=True)
    (HERE / "scores.json").write_text(
        json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
