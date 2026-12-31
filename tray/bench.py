"""One continuous unloaded exploration, pickup and unseen free-load transfer."""

import copy
from pathlib import Path

import mujoco as mj
import numpy as np

from glide.drive import DT
from nameless.models import SOURCES
from orbit.bench import check, wave_for

from .moving import CLOCK, DURATION, adjust, decide, least_squares_point, observations
from .moving import WINDOW as WIDTH
from .plant import XYZ, Table
from .policy import TOL, discover_arm, locate, path

SETTLE = 640
WINDOW = 480
TEST = 400


def sample(b, wave):
    photos = []
    ids = []
    for delay in [0.0, 0.24, 0.12, 0.12, 0.14, 0.38]:
        if delay:
            b.motion(wave, 1.6 * delay)
        p, k = b.frame(XYZ)
        photos.append(p)
        ids.append(k)
    order = [0, 1, 4, 2, 3, 5]
    packet = {
        "target": int(np.flatnonzero(ids[0] == b.n - 1)[0]),
        "pickup": b.goal.copy(),
        "destination": b.destination.copy(),
        "views": np.array([photos[j][0] for j in order]),
        "q": np.asarray(b.positions),
        "u": np.asarray(b.efforts),
    }
    packet.update({f"cloud{j}": photos[k][1] for j, k in enumerate(order)})
    return packet, [ids[k] for k in order]


class Session:
    def __init__(self, b):
        self.b = b
        self.q = list(b.positions[-2:])
        self.u = []

    def execute(self, motion, count, start=0, kick=False, test=False, origin=0):
        b = self.b
        errors = []
        for i in range(start, start + count):
            force = motion.action(i, self.q[-1], self.q[-2])
            if kick:
                arrival = round(b.impact / DT) - origin
                if arrival <= i < 40 + arrival:
                    b.d.xfrc_applied[b.block, :3] = b.hit * b.mass / (40 * DT)
                elif i == 40 + arrival:
                    b.d.xfrc_applied[:] = 0
            b.step(force)
            q, u = b.sense(force)
            self.q.append(q)
            self.u.append(u)
            if test:
                mj.mj_kinematics(b.m, b.d)
                errors.append(
                    np.r_[
                        b.d.xpos[b.block, :2] - b.destination[:2],
                        b.d.xpos[b.plate, 2] - b.destination[2],
                    ]
                )
        mj.mj_forward(b.m, b.d)
        if test:
            return float(np.max(np.linalg.norm(errors, axis=1)))

    def packet(self):
        return np.array(self.q[-WINDOW - 1 :]), np.array(self.u[-WINDOW:])


def report(estimate, b):
    p = b.d.xpos[b.block, :2].copy()
    return {
        "mass": estimate.mass,
        "point": estimate.point,
        "radius": estimate.radius,
        "residual": estimate.residual,
        "change": estimate.change,
        "truth": p,
        "location": float(np.linalg.norm(p - estimate.point)),
        "remaining": float(np.linalg.norm(b.destination[:2] - p)),
    }


def launch(root, i, seed):
    b = Table(root, i, seed)
    ref = wave_for(b.n, np.random.default_rng(231 * seed))

    def wave(t):
        q, v = ref(t / 1.6)
        return q, v / 1.6

    packet, keys = sample(b, wave)
    data = discover_arm(packet)
    body, ids, tip, theta, approach = data
    matches, tree = check(b, body, ids, keys)
    s = Session(b)
    s.execute(approach, len(approach.u) + SETTLE)
    err = b.error()
    b.deposit()
    b.trace = []
    s.execute(approach, SETTLE, len(approach.u))
    Q, U = s.packet()
    packet.update(first_q=Q, first_u=U)
    first = locate(body, tip, theta, Q, U)
    packet.update(start=np.array(s.q[-1]))
    row = {
        "seed": seed,
        "model": list(SOURCES)[i],
        "pickup": err,
        "matched": matches,
        "tree": tree,
        "mass": b.mass,
        "mu": b.mu,
        "initial": report(first, b),
        "destination": b.destination.copy(),
    }
    return s, body, tip, theta, first, row, packet


def carry(prefix, kick):
    parent, body, tip, theta, first, meta, _ = prefix
    s = copy.deepcopy(parent)
    b = s.b
    row = {
        **meta,
        "kick": kick,
        "checks": [],
        "passed": False,
        "start": b.ticks,
        "hit_time": b.impact if kick else None,
        "impulse": b.mass * b.hit if kick else None,
    }
    data = {}
    prefix_ok = bool(meta["matched"] and meta["tree"] and meta["pickup"] <= 0.002)
    row["prefix_ok"] = prefix_ok

    def done(session, plan, ix):
        # Score from the nominal last travel step, before the 200 ms hold.
        last = len(plan.u) - 2
        session.execute(plan, last - ix - 1, ix)
        return session.execute(plan, TEST + 1, last - 1, test=True)

    def correct(session, idx, local):
        return adjust(body, tip, theta, m, idx, meta["destination"], first, local)

    def point_control(label, session, idx, z, y):
        try:
            point = least_squares_point(z, y)
            row[label + "_local"] = point
            if np.linalg.norm(point - first.local) > TOL:
                alt = copy.deepcopy(session)
                plan = correct(alt, idx, point)
                row[label] = done(alt, plan, 0)
            else:
                row[label + "_keep"] = True
        except (RuntimeError, ValueError, np.linalg.LinAlgError) as e:
            row[label + "_error"] = str(e)

    try:
        m = path(body, tip, theta, s.q[-1], meta["destination"], DURATION, first)
        previous = 0
        selected = None
        # The nominal trajectory supplies identical prefixes to all policies.
        # Only the evaluator continues the nominal arm beyond a decision.
        for j, clock in enumerate(CLOCK):
            at = round(clock / DT)
            s.execute(m, at - previous, previous, kick=kick)
            previous = at
            if selected is not None and j < len(CLOCK) - 1:
                continue
            Q = np.array(s.q[-WIDTH - 1 :])
            U = np.array(s.u[-WIDTH:])
            data[f"q{j}"] = Q
            data[f"u{j}"] = U
            z, y = observations(body, tip, theta, Q, U)
            if selected is None:
                choice = decide(z, y, first.local)
                R = b.d.xmat[b.plate].reshape(3, 3)
                actual = R.T @ (b.d.xpos[b.block] - b.d.xpos[b.plate])
                log = dict(
                    **vars(choice),
                    clock=clock,
                    truth=actual,
                    slip=float(np.linalg.norm(actual[:2] - first.local)),
                )
                if choice.offset is not None:
                    log.update(
                        location=float(np.linalg.norm(choice.offset - actual[:2])),
                        covered=bool(
                            np.all(
                                (actual[:2] >= choice.bounds[:, 0])
                                & (actual[:2] <= choice.bounds[:, 1])
                            )
                        ),
                    )
                row["checks"].append(log)
                if choice.status in ("keep", "correct"):
                    selected = choice
                    row.update(action=choice.status, decision=clock)
                    if choice.status == "correct":
                        fork = copy.deepcopy(s)
                        try:
                            plan = correct(fork, at, choice.offset)
                            row["final"] = done(fork, plan, 0)
                            row["corrected_trace"] = np.array(fork.b.trace)[::4]
                        except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
                            row["error"] = str(e)
            if j == 0:
                point_control("early", s, at, z, y)
            if j == len(CLOCK) - 1:
                point_control("late", s, at, z, y)
        row["blind"] = done(s, m, previous)
        for label in ("early", "late"):
            if row.get(label + "_keep"):
                row[label] = row["blind"]
        if selected is None:
            row["error"] = "undecided"
        elif selected.status == "keep":
            row["final"] = row["blind"]
        row["passed"] = bool(
            row.get("final", np.inf) <= TOL and prefix_ok and "error" not in row
        )
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
        row["error"] = str(e)
    row.update(ticks=b.ticks, trace=np.array(b.trace)[::4])
    return row, data


def trial(args):
    from stranger.batch import dump

    root, dest, i, seed = args
    packets = {}
    rows = []
    try:
        prefix = launch(root, i, seed)
        packets.update(prefix[-1])
        for kick in (False, True):
            row, data = carry(prefix, kick)
            packets.update({f"case{int(kick)}_{k}": v for k, v in data.items()})
            rows.append(row)
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as e:
        if rows:
            raise
        for kick in (False, True):
            rows.append(
                {
                    "seed": seed,
                    "kick": kick,
                    "model": list(SOURCES)[i],
                    "passed": False,
                    "checks": [],
                    "error": str(e),
                }
            )
    np.savez_compressed(dest / "packets" / str(seed), **packets)
    return [dump(row) for row in rows]


def batch(root, dest, start=108000):
    import json
    from concurrent.futures import ProcessPoolExecutor

    (dest / "packets").mkdir(parents=True, exist_ok=True)
    args = [
        (root, dest, i, start + 4 * i + j)
        for i in (0, 1, 2, 3, 4, 6, 7)
        for j in range(4)
    ]
    with (
        ProcessPoolExecutor(max_workers=4) as pool,
        (dest / "outcomes.jsonl").open("x") as f,
    ):
        for lines in pool.map(trial, args):
            for line in lines:
                print(line, file=f, flush=True)
                row = json.loads(line)
                print(
                    row["seed"],
                    row["kick"],
                    row.get("error"),
                    row.get("decision"),
                    *[
                        round(row.get(k, -1) * 1000, 3)
                        for k in ("blind", "early", "late", "final")
                    ],
                    flush=True,
                )


if __name__ == "__main__":
    import sys

    batch(Path(sys.argv[1]), Path(sys.argv[2]))
