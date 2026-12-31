"""New first meetings. Split only after pickup and at distinct interventions."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS
from glide.drive import DT
from nameless.models import SOURCES
from reach.bench import CHECKS, trial
from stranger.batch import dump
from tray.bench import SETTLE, TEST, Session
from tray.moving import DURATION, WINDOW, adjust
from tray.plant import Table
from tray.policy import TOL, locate, path

from .policy import CLOCK, read

RULES = ("legacy", "all", "trim", "late", "adaptive", "strict")
CASES = ("push", "bias")


class Drive(Table):
    # Physically perturb one drive during carry. Its commanded effort
    # measurement is unchanged. The feedback loop observes the new positions.
    onset = None

    def step(self, u):
        if self.onset is not None and self.ticks >= self.onset:
            u = u + self.disturbance
        super().step(u)


def branch(s, plan, first, law, case, packet):
    b = s.b
    start = b.ticks
    if case == "bias":
        b.onset = start + round(b.impact / DT)
    b.trace = []
    windows = []
    outcomes = {}
    prefix = len(s.u)
    result = {"windows": windows, "rules": outcomes}
    n = b.n

    def score(arm, motion, idx, origin):
        last = len(motion.u) - 2
        arm.execute(motion, last - idx - 1, idx, kick=True, origin=origin)
        e = arm.execute(motion, TEST + 1, last - 1, test=True, kick=True, origin=origin)
        assert arm.b.ticks - start == round(DURATION / DT) + TEST
        return {"error": e, "hit": e <= TOL, "trace": np.asarray(arm.b.trace)[::4]}

    previous = None
    prev = 0
    accepted = False
    for clock in CLOCK:
        at = round(clock * 0.001 / DT)
        s.execute(plan, at - prev, prev, kick=True)
        prev = at
        last = clock == CLOCK[-1]
        Q = np.array(s.q[-WINDOW - 1 :])
        U = np.array(s.u[-WINDOW:])
        obs = read(law, first, Q, U, previous, last)
        previous = {k: obs[k] for k in ("center", "radius")}
        # The evaluator adds truth only after the policy decision.
        R = b.d.xmat[b.plate].reshape(3, 3)
        truth = (R.T @ (b.d.xpos[b.block] - b.d.xpos[b.plate]))[:2]
        obs.update(
            clock=clock,
            truth=truth,
            valid=bool(
                np.count_nonzero(abs(obs["A"] @ truth - obs["b"]) > obs["eps"]) <= 1
                and np.max(abs(truth)) <= 0.18
            ),
        )
        windows.append(obs)
        moves = {}

        def assign(method, x, mode, moves=moves):
            key = None if x is None else tuple(x)
            moves.setdefault(key, []).append((method, mode))

        if not accepted and obs["status"] == "correct":
            accepted = True
            for label in ["strict", "adaptive"]:
                assign(label, obs["center"], "disk")
        if last:
            for name, key, threshold in [
                ("legacy", "old", TOL),
                ("all", "all", 0.001),
                ("trim", "trim", 0.001),
            ]:
                x = obs[key]
                assign(
                    name,
                    x if np.linalg.norm(x - first.local) > threshold else None,
                    key,
                )
            if obs["status"] == "keep":
                x, mode = None, "keep"
            elif obs["status"] == "correct":
                x, mode = obs["center"], "disk"
            else:
                x, mode = obs["trim"], "fallback"
                if np.linalg.norm(x - first.local) <= 0.001:
                    x = None
            assign("late", x, mode)
            if not accepted:
                assign("adaptive", x, mode)
                if mode == "keep":
                    assign("strict", None, mode)
                else:
                    outcomes["strict"] = {
                        "mode": "decline",
                        "hit": False,
                        "clock": clock,
                    }
        for coord, labels in moves.items():
            row = {"clock": clock, "x": coord}
            try:
                fork = copy.deepcopy(s)
                if coord is None:
                    row.update(score(fork, plan, at, 0))
                else:
                    local = np.array(coord)
                    row["offset_error"] = np.linalg.norm(local - truth)
                    bent = adjust(
                        law.body, n, law.theta, plan, at, b.destination, first, local
                    )
                    row.update(score(fork, bent, 0, at))
            except ERRORS as e:
                row.update(failure=str(e), hit=False)
            # Store the outcome once even for coincident commands.
            trace = row.pop("trace", None)
            if trace is not None:
                result.setdefault("traces", {})[labels[0][0]] = trace
                row["trace_key"] = labels[0][0]
            for method, mode in labels:
                outcomes[method] = dict(**row, mode=mode)
    assert set(outcomes) == set(RULES)
    packet[case + "_q"] = np.asarray(s.q[prefix + 1 :])
    packet[case + "_u"] = np.asarray(s.u[prefix:])
    return result


def transfer(b, body, law, out, packet):
    q, u = np.asarray(b.positions), np.asarray(b.efforts)
    n = b.n
    approach = path(body, n, law.theta, q[-1], b.goal, 0.75, v0=law.terminal(q, u))
    s = Session(b)
    s.execute(approach, len(approach.u) + SETTLE)
    out["pickup"] = b.error()
    b.deposit()
    s.execute(approach, SETTLE, len(approach.u))
    packet["loaded_q"], packet["loaded_u"] = s.packet()
    first = locate(body, n, law.theta, *s.packet())
    out.update(estimate=first.mass, initial=first.local)
    plan = path(body, n, law.theta, s.q[-1], b.destination, DURATION, first)
    for case in CASES:
        try:
            out[case] = branch(copy.deepcopy(s), plan, first, law, case, packet)
        except ERRORS as e:
            out[case] = {"failure": str(e)}


def job(args):
    root, folder, i, j, seed = args
    row = {"source": list(SOURCES)[i], "seed": seed, "oblique": j % 2 == 1}
    try:
        b = Drive(root, i, seed)
        rng = np.random.default_rng(seed * 9323)
        if row["oblique"]:
            v = rng.normal(size=3)
            diff = b.destination - b.goal
            b.goal = b.homepoint + rng.uniform(0.03, 0.075) * v / np.linalg.norm(v)
            b.destination = b.goal + diff
        b.impact = rng.uniform(0.28, 1.23)
        b.disturbance = np.zeros(b.n)
        b.disturbance[rng.integers(b.n)] = rng.choice([-1, 1]) * rng.uniform(0.06, 0.18)
        row.update(
            goal=b.goal,
            destination=b.destination,
            truth=b.port,
            mass=b.mass,
            impact=b.impact,
            disturbance=b.disturbance,
            hit=b.hit,
        )
        out = trial(b, seed, "direct", max(CHECKS), folder, continuation=transfer)
        for key in ["delivery", "passed", "forced", "policy"]:
            del out[key]
        row["run"] = out
    except ERRORS as e:
        row["failure"] = str(e)
    if folder:
        (folder / f"{seed}.json").write_text(dump(row) + "\n")
    data = row.get("run", {})
    print(
        seed,
        data.get("ready"),
        row.get("failure", data.get("failure", "")),
        [
            data.get(k, {}).get("failure")
            or [
                round(r.get("error", -1) * 1000, 2)
                for r in data.get(k, {}).get("rules", {}).values()
            ]
            for k in CASES
        ],
        flush=True,
    )
    return seed


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    jobs = [(root, folder, i, j, 112000 + 6 * i + j) for i in ARMS for j in range(6)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, jobs))
