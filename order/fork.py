"""Additional proposals from saved encounters. Only this evaluator sees the plant."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from tare.blind import HiddenServo
from tare.policy import execute
from tare.score import assess

from .audit import audit
from .robust import plan
from .study import TRIALS


def restore(row, x):
    """Recover the state after the last loaded sample using the sensor RNG."""
    s = HiddenServo(row["seed"], row["axes"], "load")
    s.start = x["start"]
    s.velocity = x["velocity"]
    s.drive.couple()
    n = s.r.n
    s.clock = len(x["a"]) + len(x["bridge"]) + len(x["b"]) - 1
    s.measure.bit_generator.advance(2 * n * s.clock)
    y = x["b"][-1]
    s.drive.q, s.drive.v = (
        y - s.measure.uniform(-1.0, 1.0, (2, n)) * np.array([1e-6, 1e-5])[:, None]
    )
    s.step(x["v"][-1])
    np.testing.assert_allclose(s.drive.q, x["new_states"][0], rtol=0.0, atol=1e-13)
    obs = x["new_obs" if row["new"]["stop"] == "home" else "new_intermediate_obs"][0]
    check = s.fork().read(x["new_commands"][:1])[0]
    np.testing.assert_allclose(check, obs, rtol=0.0, atol=1e-12)
    return s.fork()


def compare(row, x, folder):
    info = {"seed": row["seed"]}
    if "new_W" not in x:
        info["stop"] = "unavailable"
        return info
    o = np.array(row["order"])
    D = np.max(abs(x["D"]), axis=0)[np.ix_(o, o, o)]
    initial = x["new_reference"]
    start, dq = x["a"][row["estimated"]][:, o]
    result, goal = plan(
        D,
        x["new_W"],
        x["new_P"],
        x["new_up"],
        np.isin(o, row["slides"]),
        start,
        dq,
        row["height"],
        initial[o],
    )
    info.update(result)
    if goal is not None:
        q = initial.copy()
        q[o] = goal
        info["q"] = q.tolist()
        if row["new"]["stop"] == "home" and np.array_equal(initial, q):
            info["source"] = "shared"
            info["result"] = row["new"]["forced"]
        else:
            s = restore(row, x)
            log = execute(len(q), s.read, x["b"][-1, 0], q)
            info["source"] = "fork"
            info["result"] = assess(s, s.states[-200:])
            np.savez(
                folder / f"{row['seed']}.npz",
                obs=log,
                commands=s.commands,
                states=s.states,
                q=q,
            )
        info["pass"] = info["result"]["ok"] and row["pull"] is None
    return info


def run(folder, out, wait=False):
    out.mkdir(exist_ok=True, parents=True)
    pending = [s for s, _ in TRIALS if not (out / f"{s}.json").exists()]
    while pending:
        ready = [s for s in pending if (folder / f"{s}.json").exists()]
        if not ready:
            if not wait:
                raise FileNotFoundError(pending[0])
            time.sleep(15)
        for s in ready:
            row = json.loads((folder / f"{s}.json").read_text())
            with np.load(folder / f"{s}.npz") as raw:
                r = compare(row, raw, out)
                diagnostic = audit(row, raw)
            print(s, r["stop"], r.get("pass"), flush=True)
            file = out / f"{s}.json"
            file.with_suffix(".tmp").write_text(
                json.dumps([r, diagnostic], allow_nan=False)
            )
            file.with_suffix(".tmp").replace(file)
            pending.remove(s)
    rows = [json.loads((out / f"{s}.json").read_text()) for s, _ in TRIALS]
    for i, name in enumerate(["robust", "audit"]):
        (out / f"{name}.json").write_text(
            json.dumps([r[i] for r in rows], indent=2) + "\n"
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--wait", action="store_true")
    args = ap.parse_args()
    run(args.folder, args.out, args.wait)
