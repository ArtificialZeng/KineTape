"""Paired evaluator. A controller gets goal, port count, its own commands and measurements."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from chord.audit import reference
from chord.metric import inertia
from weave.policy import join

from .control import diagnose, finish, probe, reach
from .identify import fit
from .plant import Flight
from .survey import LEG, survey, turns

GROUPS = [("serial", 2391000, 48), ("tree", 2392000, 48)]
SEVEN = ["healthy"] + ["hold" + str(i) for i in range(6)]
OTHER = ["early_off", "early_hold", "late_off"]
OK = {"mode": "normal", "port": -1, "at": -1}
FAIL = (ValueError, np.linalg.LinAlgError)


def degrees(T):
    return np.rad2deg(Rotation.from_matrix(T).magnitude())


def vector(T):
    return Rotation.from_matrix(T).as_rotvec()


def audit(r, body, files):
    model, z, d, rank = body
    poses = np.random.default_rng(r.seed + 98765).uniform(-1.0, 1.0, (20, r.n))
    target = reference(r, poses)
    F = inertia(model, z, poses)
    scale = np.sum(target * F) / np.sum(target * target)
    files.update(metric=F, physical=target, poses=poses, coef=z, drives=d)
    return {
        "parents": model[0],
        "tree": np.array_equal(model[0], r.parent),
        "rank": rank,
        "scale": scale,
        "relative": np.linalg.norm(F - scale * target) / np.linalg.norm(scale * target),
    }


def execute(r, snap, sol, files, key, branch=0):
    if isinstance(sol, str):
        return {"success": False, "invalid": sol}
    command, forecasts, calls = sol
    predicted = forecasts[branch]
    r.restore(snap)
    actual = turns(np.vstack((r.step(command)[1], r.state[4:8])))
    err = degrees(r.goal.T @ actual)
    hold = err[500:].max()
    estimated = degrees(r.goal.T @ predicted[500:]).max()
    files[key + "_tape"] = command
    files[key + "_forecast"] = vector(predicted)
    files[key + "_actual"] = vector(actual)
    return {
        "success": hold <= 0.25,
        "deg": hold,
        "forecast": estimated,
        "confident": estimated <= 0.12,
        "peak": degrees(predicted.transpose(0, 2, 1) @ actual).max(),
        "calls": calls,
    }


def planned(*args):
    try:
        return finish(*args)
    except FAIL as exc:
        return str(exc)


def case(args):
    seed, group, out = args
    r = Flight(seed, group == "serial", "normal")
    n = r.n
    random_port = r.j
    raw, u = survey(n, r.sites, r.play)
    before = r.save()
    files = {"survey": np.column_stack((u, *raw))}
    survey_deg = [
        degrees(T.T @ turns(raw[1][stop - 50 : stop])).max()
        for stop, T in zip(range(LEG, 3 * LEG + 1, LEG), r.sites)
    ]
    row = {
        "seed": seed,
        "group": group,
        "parent": r.parent,
        "sites": vector(r.sites),
        "goal": vector(r.goal),
        "survey": survey_deg,
        "events": {},
    }

    def save():
        if out:
            np.savez_compressed(out / f"{seed}.npz", **files)
        return row

    try:
        body = fit(raw, u)
        v = reach(body, u[-1], turns(raw[1][-1]), r.goal)
    except FAIL as exc:
        row["invalid"] = str(exc)
        return save()
    row["model"] = audit(r, body, files)
    events = [("healthy", "normal", random_port, r.late)] + [
        (f"hold{i}", "stale", i, r.late) for i in range(n)
    ]
    events.extend(
        [
            ("early_off", "off", random_port, r.early),
            ("early_hold", "stale", random_port, r.early),
            ("late_off", "off", random_port, r.late),
        ]
    )
    common = None
    for name, mode, port, at in events:
        r.set_event(mode, port, at)
        r.restore(before)
        x = r.step(v)
        h = diagnose(body, u[-1], v, x)
        a, ask = probe(body, v[-1], h, "ask", turns(x[1][-1]), r.goal)
        rec = {
            "event": mode,
            "port": port if mode != "normal" else -1,
            "at": at if mode != "normal" else -1,
            "first": h,
            "ask": ask,
        }
        row["events"][name] = rec
        here = r.save()
        key = "common" if name in SEVEN else name
        if name in SEVEN and name != "healthy":
            assert np.array_equal(files["common_slew"], np.column_stack((v, *x)))
        else:
            files[key + "_slew"] = np.column_stack((v, *x))
        for enabled, policy in [(False, "wait"), (True, "move")]:
            r.restore(here)
            action, _ = probe(
                body,
                v[-1],
                h,
                policy if not enabled else "always",
                turns(x[1][-1]),
                r.goal,
            )
            if enabled == ask:
                np.testing.assert_array_equal(a, action)
            y = r.step(action)
            t = np.vstack((v, action))
            o = join([x, y])
            snap = r.save()
            base = name + "_" + policy
            obs = np.column_stack((action, *y))
            if not enabled and name in SEVEN and name != "healthy":
                assert np.array_equal(files["healthy_wait_read"], obs)
                p, sol, robust = common
            else:
                files[base + "_read"] = obs
                p = diagnose(body, u[-1], t, o)
                sol = planned(body, u[-1], t, o, p, r.goal)
                if not enabled and name == "healthy":
                    robust = planned(body, u[-1], t, o, OK, r.goal, True)
                    common = p, sol, robust
            scored = execute(r, snap, sol, files, base)
            good = p["mode"] == mode and p["port"] == rec["port"]
            scored.update(
                verdict=p,
                correct=good,
                progress=degrees(r.goal.T @ turns(x[1][-1]))
                - degrees(r.goal.T @ turns(y[1][-1])),
            )
            rec[policy] = scored
            if enabled == ask:
                healthy = (
                    sol
                    if p["mode"] == "normal"
                    else planned(body, u[-1], t, o, OK, r.goal)
                )
                rec["ignore"] = (
                    scored
                    if healthy is sol
                    else execute(r, snap, healthy, files, name + "_ignore")
                )
            if not enabled and name in SEVEN:
                rec["shared"] = execute(
                    r, snap, robust, files, name + "_shared", SEVEN.index(name)
                )
        rec["use"] = "move" if ask else "wait"
    row["identical"] = True
    return save()


def run():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=1)
    a = p.parse_args()
    a.out.mkdir(exist_ok=True, parents=True)
    tasks = [(seed, g, a.out) for g, s, k in GROUPS for seed in range(s, s + k)]
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = []
        for row in pool.map(case, tasks):
            rows.append(row)
            if len(rows) % 8 == 0:
                print(len(rows), flush=True)
    Path("drift/scores.json").write_text(
        json.dumps(
            rows, default=lambda x: x.tolist(), allow_nan=False, separators=(",", ":")
        )
        + "\n"
    )


if __name__ == "__main__":
    run()
