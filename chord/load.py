"""A separate delivery benchmark. All methods use one identical measured prefix."""

from copy import deepcopy

import numpy as np

from orbital.plant import Carriage
from orbital.policy import start
from orbital.study import hold, matrix, rms
from pivot.body import empty

from .carry import deliver
from .planner import empty_model
from .study import run


def branch(r, prefix, drives, mode, files):
    state, trace, preds = deliver(prefix, drives, r.goal, r.act, mode)
    ticks = r.clock - r.launch
    distance = hold(r)
    truth = np.vstack(r.positions)
    files[mode + "_truth"] = truth
    files[mode + "_tape"] = np.vstack([matrix(item) for item in r.log[3:]])
    for k, t in enumerate(trace):
        t["actual"] = r.positions[k][-1]
        t["error_mm"] = np.linalg.norm(t["position"] - t["actual"]) * 1.0e3
    if preds:
        files[mode + "_prediction"] = np.vstack(preds)
        for k, x in enumerate(preds):
            err = x - r.positions[k + 1]
            trace[k].update(rms_mm=rms(err), end_mm=1.0e3 * np.linalg.norm(err[-1]))
    return {
        "state": state,
        "ticks": ticks,
        "mm": distance.max(),
        "trace": trace,
        "success": bool(state == "stop" and distance.max() <= 1.0),
        "travel": 1.0e3
        * np.linalg.norm(np.diff(truth[699:ticks], axis=0), axis=1).sum(),
    }


def case(args):
    seed, out = args
    r = Carriage(seed, "tip")
    prefix = start(6, r.act, r.guide, r.attach)
    files = {
        name: matrix(item) for name, item in zip(("free", "guide", "probe"), r.log)
    }
    row = {
        "seed": seed,
        "goal": r.goal,
        "theta": r.theta,
        "holder": r.holder,
        "parent": r.parent,
        "K": r.K,
        "C": r.C,
        "axes": r.directions,
        "changes": r.onsets,
    }
    if prefix:
        _, drives = empty_model(prefix[0], prefix[1], r.log[0][2:], empty(6))
        arms = ("world", "local", "random")
        for name in arms:
            row[name] = branch(deepcopy(r), prefix, drives, name, files)
        files["force"] = r.force[: max(row[a]["ticks"] for a in arms) + 101]
    if out:
        np.savez_compressed(out / f"{seed}.npz", **files)
    return row


if __name__ == "__main__":
    run(case, [(s,) for s in range(2384000, 2384128)], "delivery")
