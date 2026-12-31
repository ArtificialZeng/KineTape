"""An unexpected later disturbance can invalidate an earlier keep decision."""

import copy
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .bench import TEST, launch
from .moving import DURATION, WINDOW, adjust, observations, point_fit
from .policy import TOL, path

CLOCK = tuple(range(340, 1511, 90))
RULES = ("nominal", "fixed1060", "fixed1420", "reactive", "watch")
THRESHOLD = 0.009
SHIFT = TOL


def monitor(body, tip, theta, old, Q, U):
    z, y = observations(body, tip, theta, Q, U)
    center, defect = point_fit(z, y)
    change = float(np.linalg.norm(center - old))
    action = "wait" if defect > THRESHOLD else "keep" if change <= SHIFT else "correct"
    return {"local": center, "defect": defect, "change": change, "action": action}


def replay(packet, case):
    from .policy import discover_arm, locate

    body, _, tip, theta, _ = discover_arm(packet)
    old = locate(body, tip, theta, packet["first_q"], packet["first_u"]).local
    q, u = packet[case + "_q"], packet[case + "_u"]
    history = []
    for clock in CLOCK:
        end = round(clock * 0.001 / DT)
        obs = monitor(
            body, tip, theta, old, q[end - WINDOW : end + 1], u[end - WINDOW : end]
        )
        history.append(obs)
        if obs["action"] == "correct":
            break
    return history


def assess(prefix, case):
    parent, body, tip, theta, first, meta, _ = prefix
    s = copy.deepcopy(parent)
    b = s.b
    kick = case != "quiet"
    if case == "late":
        b.impact = 0.93 + 0.30 * (b.impact - 0.10) / 0.36
    start = b.ticks
    out = {
        **meta,
        "case": case,
        "start": start,
        "time": b.impact if kick else None,
        "impulse": b.hit * b.mass if kick else None,
        "windows": [],
        "rules": {},
    }
    valid = bool(meta["pickup"] <= 0.002 and meta["tree"] and meta["matched"])
    out["prefix_ok"] = valid
    at_q = len(s.q) - 1
    at_u = len(s.u)

    def finish(session, plan, idx, origin):
        last = len(plan.u) - 2
        session.execute(plan, last - idx - 1, idx, kick=kick, origin=origin)
        error = session.execute(
            plan, TEST + 1, last - 1, kick=kick, test=True, origin=origin
        )
        assert session.b.ticks - start == round(DURATION / DT) + TEST
        return {"peak": error, "passed": valid and error <= TOL}

    try:
        plan = path(body, tip, theta, s.q[-1], meta["destination"], DURATION, first)
        previous = 0
        for t in CLOCK:
            at = round(t * 0.001 / DT)
            s.execute(plan, at - previous, previous, kick=kick)
            previous = at
            Q = np.array(s.q[-WINDOW - 1 :])
            U = np.array(s.u[-WINDOW:])
            obs = monitor(body, tip, theta, first.local, Q, U)
            R = b.d.xmat[b.plate].reshape(3, 3)
            actual = R.T @ (b.d.xpos[b.block] - b.d.xpos[b.plate])
            out["windows"].append({**obs, "clock": t, "truth": actual})
            # Identical interventions are executed only once per shared prefix.
            apply = []
            if t in (1060, 1420) and obs["change"] > TOL:
                apply.append(f"fixed{t}")
            if "reactive" not in out["rules"] and obs["change"] > SHIFT:
                apply.append("reactive")
            if "watch" not in out["rules"] and obs["action"] == "correct":
                apply.append("watch")
            if apply:
                alt = copy.deepcopy(s)
                try:
                    bent = adjust(
                        body,
                        tip,
                        theta,
                        plan,
                        at,
                        meta["destination"],
                        first,
                        obs["local"],
                    )
                    result = finish(alt, bent, 0, at)
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
                    result = {"passed": False, "error": str(e)}
                for key in apply:
                    out["rules"][key] = {**result, "at": t}
                if "watch" in apply:
                    out["watch_trace"] = np.array(alt.b.trace)[::4]
        base = finish(s, plan, previous, 0)
        for key in RULES:
            if key not in out["rules"]:
                out["rules"][key] = {**base, "at": None}
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
        out["error"] = str(e)
    out["trace"] = np.array(b.trace)[::4]
    data = {case + "_q": np.array(s.q[at_q:]), case + "_u": np.array(s.u[at_u:])}
    return out, data


CASES = ("quiet", "early", "late")


def one(args):
    root, dest, i, seed = args
    packets = {}
    rows = []
    try:
        prefix = launch(root, i, seed)
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
        rows = [
            {
                "seed": seed,
                "model": list(SOURCES)[i],
                "error": str(e),
                "case": case,
                "rules": {},
                "windows": [],
            }
            for case in CASES
        ]
    else:
        packets.update(prefix[-1])
        for case in CASES:
            row, stream = assess(prefix, case)
            rows.append(row)
            packets.update(stream)
    np.savez_compressed(dest / "packets" / str(seed), **packets)
    return list(map(dump, rows))


def batch(root, dest):
    (dest / "packets").mkdir(parents=True, exist_ok=True)
    args = [
        (root, dest, i, 109000 + 3 * i + j)
        for i in (0, 1, 2, 3, 4, 6, 7)
        for j in range(3)
    ]
    with (
        ProcessPoolExecutor(max_workers=4) as pool,
        (dest / "outcomes.jsonl").open("x") as f,
    ):
        for records in pool.map(one, args):
            for s in records:
                r = json.loads(s)
                print(s, file=f, flush=True)
                print(
                    r["seed"],
                    r["case"],
                    r.get("error"),
                    *[
                        round(r["rules"].get(k, {}).get("peak", -1) * 1000, 2)
                        for k in RULES
                    ],
                    flush=True,
                )


if __name__ == "__main__":
    import sys

    batch(Path(sys.argv[1]), Path(sys.argv[2]))
