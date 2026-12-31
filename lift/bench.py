"""One unknown arm, one pickup and a specified final position and orientation."""

import copy
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.audit import reference
from glide.drive import DT, LIMIT
from orbit.approach import trial as approach
from orbit.bench import Scene
from stranger.batch import dump
from transport.bench import load_mass, sample_payload
from turn.control import log

from .control import Planner


def push(b, u):
    if max(abs(u)) > LIMIT:
        raise ValueError("pulse exceeds torque limit")
    v = b.qv()[1]
    b.step(u)
    return (b.qv()[1] - v) / DT


def score(b, path, commands, orientation):
    b = copy.deepcopy(b)
    worst = np.zeros(2)
    trace = []
    try:
        for j, u in enumerate(commands, 1):
            b.step(u)
            if j >= 1500 or j % 25 == 0:
                mj.mj_kinematics(b.m, b.d)
                R = b.d.xmat[b.bodies[-1]].reshape(3, 3)
                if j >= 1500:
                    worst = np.maximum(
                        worst, [b.error(), np.linalg.norm(log(orientation.T @ R))]
                    )
                if j % 25 == 0:
                    trace.append([DT * j, *b.raw()[b.target], *R[:, 0], *R[:, 1]])
        err = float(np.max(abs(reference(b, path) - commands)))
        return {
            "point": worst[0],
            "angle": float(np.rad2deg(worst[1])),
            "maximum": err,
            "passed": bool(
                worst[0] <= 0.002 and worst[1] <= np.deg2rad(0.2) and err <= 0.055
            ),
            "trace": np.round(trace, 8),
        }
    except ValueError as exc:
        return {"passed": False, "error": str(exc)}


def trial(root, i, seed, *, sensitive=False, robust=False, prefix=None):
    rng = np.random.default_rng(seed * 77)
    b = Scene(root, i, seed, 0.0)
    R0 = b.d.xmat[b.bodies[-1]].reshape(3, 3).copy()
    if prefix is None:
        first, p = approach(root, i, seed, scene=b)
    else:
        # Replay only the continuation at the archived docking state.
        with np.load(prefix, allow_pickle=False) as z:
            p = {
                k: z[k]
                for k in (
                    "goal",
                    "measurements",
                    "target",
                    "cloud0",
                    "cloud1",
                    "cloud2",
                )
            }
            b.pose(z["dock"], np.eye(3)[2])
        first = {"name": str(i), "passed": True, "stop": "stored dock"}
    r = {
        "seed": seed,
        "model": first["name"],
        "pickup": first["passed"],
        "pickup_stop": first["stop"],
        "initial_orientation": R0,
    }
    if not first["passed"]:
        return r, p
    try:
        r["dock_speed"] = float(max(abs(b.qv()[1])))
        b.d.qvel[:] = 0.0
        q = b.qv()[0]
        detached = copy.deepcopy(b)
        scale = [0.10, 0.25, 0.45, 0.65][seed % 4]
        r["scale"] = scale
        qgoal = np.clip(q + rng.uniform(-scale, scale, b.n), -0.67, 0.67)
        b.goal = detached.pose(qgoal, np.eye(3)[2])[0][b.target]
        target = detached.d.xmat[b.bodies[-1]].reshape(3, 3).copy()
        mass, c, I = sample_payload(b, rng)
        twin = copy.deepcopy(b)
        load_mass(b, mass, c, I)
        hold = (b.d.qfrc_bias - b.d.qfrc_passive)[b.order] * b.gain
        p.update(dock=q, destination=b.goal, rotation=target @ R0.T, hold=hold)
        r.update(
            remaining=b.error(),
            rotation=float(
                np.rad2deg(
                    np.linalg.norm(log(target.T @ b.d.xmat[b.bodies[-1]].reshape(3, 3)))
                )
            ),
            mass=mass,
        )
        if prefix is not None:
            with np.load(prefix, allow_pickle=False) as z:
                for key in ("dock", "destination", "rotation", "hold"):
                    np.testing.assert_allclose(p[key], z[key], atol=1e-8)
        planner = Planner(p, robust=robust)
        a1 = push(b, planner.first)
        p.update(a1=a1, u1=planner.first)
        path, commands, note = planner.after_one(a1)
        r.update(one=note, reads=1)
        if note["allow"]:
            if sensitive:
                from .risk import screen

                r["screen"] = screen(planner.s, path, commands)
            axis = R0.T @ planner.s.R.T @ planner.s.axis
            change = mass * 0.25**2 * (np.eye(3) - np.outer(axis, axis))
            load_mass(twin, mass, c, I + change)
            h2 = (twin.d.qfrc_bias - twin.d.qfrc_passive)[twin.order] * twin.gain
            t1 = push(twin, planner.first)
            r.update(
                chosen="one",
                hold_gap=float(max(abs(h2 - hold))),
                first_gap=float(max(abs(t1 - a1))),
            )
            one = score(b, path, commands, target)
            two = score(twin, path, commands, target)
            note.update(base=one, twin=two, both=one["passed"] and two["passed"])
            if not sensitive or r["screen"]["accept"]:
                return r, p
            # The old plan was evaluated on forks. The second observation
            # can now distinguish these SAME loads, so plan each separately.
            r.update(chosen="decline", reads=2, changed=True)
            u2 = planner.second()
            a2 = push(b, u2)
            t2 = push(twin, u2)
            p.update(u2=u2, a2=a2, other_a2=t2)
            alt = copy.deepcopy(planner)
            r.update(planner.identify(a2))
            alt.identify(t2)
            name, options = planner.choose()
            other, choices = alt.choose()
            r.update(other_choice=other, second_separation=float(max(abs(t2 - a2))))
            if "decline" in (name, other):
                return r, p
            path, u, diag = options[name]
            path2, v, extra = choices[other]
            a = score(b, path, u, target)
            d = score(twin, path2, v, target)
            r["chosen"] = name
            r[name] = {
                **diag,
                "base": a,
                "twin": d,
                "other_gap": extra["gap"],
                "both": a["passed"] and d["passed"],
            }
            return r, p
        u2 = planner.second()
        r.update(
            requested=planner.requested_peak,
            applied=float(max(abs(u2))),
            adapted=planner.adapted,
        )
        a2 = push(b, u2)
        p.update(a2=a2, u2=u2)
        r["reads"] = 2
        r.update(planner.identify(a2))
        r["chosen"], programs = planner.choose()
        n = R0.T @ planner.n
        S = 0.5 * np.trace(I) * np.eye(3) - I
        delta = 1.6 / (n @ np.linalg.solve(S, n))
        load_mass(twin, mass, c, I + delta * np.outer(n, n))
        h2 = (twin.d.qfrc_bias - twin.d.qfrc_passive)[twin.order] * twin.gain
        t1 = push(twin, planner.first)
        t2 = push(twin, u2)
        r.update(
            delta=delta,
            hold_gap=float(max(abs(h2 - hold))),
            first_gap=float(max(abs(t1 - a1))),
            second_gap=float(max(abs(t2 - a2))),
        )
        for name, (path, u, note) in programs.items():
            r[name] = note
            if note["peak"] > LIMIT or note["coordinate"] > 0.9:
                note.update(both=False, error="path")
                continue
            one = score(b, path, u, target)
            two = score(twin, path, u, target)
            note.update(base=one, twin=two, both=one["passed"] and two["passed"])
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        r["error"] = str(exc)
    return r, p


if __name__ == "__main__":
    root, dest = map(Path, sys.argv[1:3])
    robust = sys.argv[3:] == ["--robust"]
    sensitive = robust or sys.argv[3:] == ["--pose"]
    (dest / "packets").mkdir(parents=True, exist_ok=True)
    with (dest / "results.jsonl").open("w") as f:
        for i in [0, 1, 2, 3, 4, 6, 7]:
            for k in range(4):
                seed = (
                    (107000 if robust else 106000 if sensitive else 105000) + 4 * i + k
                )
                r, p = trial(root, i, seed, sensitive=sensitive, robust=robust)
                np.savez_compressed(dest / "packets" / str(seed), **p)
                print(dump(r), file=f, flush=True)
                print(
                    seed,
                    r.get("error"),
                    [
                        (m, r.get(m, {}).get("both"), r.get(m, {}).get("gap"))
                        for m in ["direct", "lift"]
                    ],
                    flush=True,
                )
