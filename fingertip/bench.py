"""Matched first encounters. Only the evaluator can inspect the MuJoCo body."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump
from tray.bench import SETTLE, TEST, Session
from tray.moving import DURATION, WINDOW, adjust, observations, point_fit
from tray.plant import Table
from tray.policy import TOL, locate, path

from .policy import choose, excitation, model, ready

ARMS = (0, 1, 2, 3, 4, 6, 7)
METHODS = ("short", "active", "matched")
ERRORS = (ValueError, RuntimeError, np.linalg.LinAlgError)


def acquire(b, frames, rng, action, count):
    for _ in range(count):
        b.motion(action, 0.02)
        tip = b.raw()[b.target]
        frames.append(tip + rng.uniform(-5.0e-5, 5.0e-5, 3))


def finish(b, body, law, out, packet):
    q, u = np.asarray(b.positions), np.asarray(b.efforts)
    theta = law.theta
    n = b.n
    approach = path(body, n, theta, q[-1], b.goal, 0.75, v0=law.terminal(q, u))
    s = Session(b)
    s.execute(approach, len(approach.u) + SETTLE)
    out["pickup"] = b.error()
    b.deposit()
    s.execute(approach, SETTLE, len(approach.u))
    packet["loaded_q"], packet["loaded_u"] = s.packet()
    first = locate(body, n, theta, *s.packet())
    out.update(
        estimate=first.mass,
        location=np.linalg.norm(first.point - b.d.xpos[b.block, :2]),
    )
    plan = path(body, n, theta, s.q[-1], b.destination, DURATION, first)
    b.impact = 0.93 + 0.30 * (b.impact - 0.10) / 0.36
    b.trace = []
    at = round(1.51 / DT)
    s.execute(plan, at, kick=True)
    packet["last_q"] = np.array(s.q[-WINDOW - 1 :])
    packet["last_u"] = np.array(s.u[-WINDOW:])
    loc, defect = point_fit(
        *observations(body, n, theta, packet["last_q"], packet["last_u"])
    )
    change = float(np.linalg.norm(loc - first.local))
    out.update(change=change, defect=defect, impact=b.impact)
    offset = at
    if change > TOL:
        plan = adjust(body, n, theta, plan, at, b.destination, first, loc)
        offset = 0
    remain = round(DURATION / DT) - at - 1
    s.execute(plan, remain, start=offset)
    error = s.execute(plan, TEST + 1, start=offset + remain, test=True)
    out.update(error=error, trace=np.asarray(b.trace)[::4])
    out["delivery"] = bool(out["pickup"] <= 0.002 and error <= TOL)
    out["passed"] = out["delivery"] and out["graph"]


def first(b, p):
    return model(np.asarray(b.positions), np.asarray(b.efforts), np.asarray(p))


def decide(b, state, stage):
    body, _, diag, _ = state
    opts = choose(
        body, np.asarray(b.positions), b.goal.copy(), b.destination.copy(), stage, diag
    )
    diag["ready"] = ready(diag)
    return opts


def run(root, i, seed, store):
    result = {"seed": seed, "source": list(SOURCES)[i]}
    try:
        base = Table(root, i, seed)
        axes = base.d.xaxis[base.order].copy() * base.gain[:, None]
        origin = base.d.xanchor[base.order].copy()
        result.update(
            mass=base.mass,
            truth=base.port,
            gains=base.gain,
            goal=base.goal,
            destination=base.destination,
            axes=axes,
            origin=origin,
        )
        noise = np.random.default_rng(4531 * seed)
        frames = [base.raw()[base.target] + noise.uniform(-5.0e-5, 5.0e-5, 3)]
        acquire(base, frames, noise, excitation(base.n), 110)
        initial = first(base, frames)
        arcs = decide(base, initial, 0)
    except ERRORS as e:
        result["failure"] = str(e)
        return result
    for key in METHODS:
        if key == "active" and initial[2]["ready"]:
            result[key] = result["short"]
            continue
        if key == "matched" and (
            len(result["active"]["attempts"]) == 1
            or all(d.get("choice") == 0 for d in result["active"]["attempts"][:-1])
        ):
            result[key] = result["active"]
            continue
        b, p, rng = copy.deepcopy((base, frames, noise))
        state = initial
        choices = arcs
        attempts = [state[2]]
        out = result[key] = {"attempts": attempts, "passed": False, "delivery": False}
        packet = {}
        try:
            cap = {
                "short": 0,
                "active": 2,
                "matched": len(result.get("active", {}).get("attempts", [])) - 1,
            }[key]
            for stage in range(cap):
                if key == "active" and state[2]["ready"]:
                    break
                arc = choices[int(key == "matched")]
                start = b.ticks * DT

                def segment(t, arc=arc, start=start):
                    return arc(t - start), arc(t - start, 1)

                acquire(b, p, rng, segment, 70)
                state = model(
                    np.asarray(b.positions),
                    np.asarray(b.efforts),
                    np.asarray(p),
                    state[3],
                )
                attempts.append(state[2])
                choices = decide(b, state, stage + 1)
            body, law, d, _ = state
            sequence = body.motors
            cross = body.v + np.cross(body.w, origin[sequence])
            out.update(
                graph=bool(np.array_equal(sequence, base.port)),
                gain_error=np.max(abs(body.gains - abs(base.gain))),
                angular_error=np.max(np.linalg.norm(body.w - axes[sequence], axis=1)),
                line_error=np.max(np.linalg.norm(cross, axis=1) / body.gains[sequence]),
                w=body.w,
                v=body.v,
                seconds=b.ticks * DT,
                home=body.start.p[-1],
            )
            if not d["ready"] and key == "active":
                out["abstain"] = True
            finish(b, body, law, out, packet)
        except ERRORS as e:
            out["failure"] = str(e)
        packet.update(
            tip=p, q=b.positions, u=b.efforts, pickup=b.goal, destination=b.destination
        )
        if store is not None:
            np.savez_compressed(store / f"{seed}-{key}.npz", **packet)
    return result


def job(args):
    root, i, seed, target = args
    r = run(root, i, seed, target)
    (target / f"{seed}.json").write_text(dump(r) + "\n")
    print(
        seed,
        *[
            r[k].get("failure", round(r[k].get("error", -1) * 1.0e3, 2))
            if k in r
            else r["failure"]
            for k in METHODS
        ],
        flush=True,
    )
    return seed


if __name__ == "__main__":
    root, target = map(Path, sys.argv[1:3])
    target.mkdir(parents=True, exist_ok=True)
    jobs = [(root, i, 110000 + 3 * i + j, target) for i in ARMS for j in range(3)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, jobs))
