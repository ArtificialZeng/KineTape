"""Run each controller from a shared prefix, with the same unseen load."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from fingertip.bench import ARMS, ERRORS
from fulcrum.motion import leg, window
from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .design import blind, choose, frame, log, plan, tilt
from .pickup import pickup
from .plant import Sphere
from .sense import effort, inertia, observe


def assess(s, out, d):
    """Evaluation only. Score relative 3D orientation at every hold tick."""
    a = s.b
    b = a.p
    rows = np.array(b.log)
    assert len(rows) == 7601
    target = Rotation.from_rotvec([0.0, 0.0, b.angle]).as_matrix()
    cargo = rows[:, 6:15].reshape(-1, 3, 3)
    tray = rows[:, 15:24].reshape(-1, 3, 3)
    relative = cargo @ cargo[0].T
    actual = tray @ tray[0].T
    error = np.linalg.norm(log(relative @ target.T), axis=1)
    slip = np.linalg.norm(log(relative @ actual.transpose(0, 2, 1)), axis=1)
    last = rows[-401:]
    displacement = np.array(a.allq[-401:])[:, a.hide] - a.rest[a.hide]
    idle = ~np.isin(out["off"], b.chain)
    q = np.zeros(b.n)
    q[out["off"]] = d["command"]
    ideal = frame(b.axis[b.chain], q[b.chain])[0]
    d.update(
        orientation=max(error[-401:]),
        ideal=np.linalg.norm(log(ideal @ target.T)),
        dock=np.max(np.linalg.norm(last[:, :3] - b.destination, axis=1)),
        offset=np.max(np.linalg.norm(last[:, 3:6] - target @ rows[0, 3:6], axis=1)),
        parking=np.max(abs(displacement[:, idle]), initial=0.0),
        slip=max(slip),
        trace=np.column_stack([rows[:, :6], log(relative), error])[::40],
    )


def command(decision, turn, mode):
    ids = decision["order"]
    if not len(ids):
        raise ValueError("no observed output")
    if mode == "reverse":
        ids = ids[::-1]
    if mode == "magnitude":
        C = decision["D"] * np.linalg.norm(decision["W"], axis=1)
        ids = ids[np.argsort(-C[ids])]
    if mode == "averaged":
        ids = np.sort(ids)
    q = np.zeros(len(decision["W"]))
    if mode == "averaged":
        q[ids] = blind(decision["W"][ids], turn)
    else:
        q[ids] = plan(decision["W"][ids], turn, linear=mode == "linear")
    if max(abs(q)) > 1.0:
        raise ValueError("wrist travel bound")
    return q


def finish(s, law, first, out, packet, mode, decision):
    b = out["branches"][mode] = {}
    try:
        a = s.b
        q = b["command"] = command(decision, a.p.angle, mode)
        remain = 3.8 - (a.ticks - a.load_start) * DT
        leg(s, law, first, a.destination, np.zeros(2), remain - 0.43, remain, q)
        if mode == "ordered":
            packet["run_q"] = np.array(a.allq[a.load_start :])
            packet["run_u"] = np.array(a.allu[a.load_start :])
        assess(s, out, b)
    except ERRORS as exc:
        b["failure"] = str(exc)


def move(s, law, first, d, packet):
    a = s.b
    ix, off = a.ix, d["off"]
    c = d["c"] = inertia(law.body, packet["approach_q"], packet["approach_u"], ix, off)
    bias = effort(packet["empty_u"], off)
    observations = []
    for j in range(3):
        q, u = window(s)
        packet[f"q{j}"], packet[f"u{j}"] = q, u
        h, y = observe(law.body, bias, ix, off, q, u)
        observations.append((h, y))
        policy = choose(c, first, a.p.angle, observations)
        d["reads"].append(dict(h=h, y=y, **policy))
        if policy["enough"]:
            break
        if not j:
            finish(copy.deepcopy(s), law, first, d, packet, "early", policy)
        if j == 2:
            raise ValueError("uncertain transmission")
        up = tilt(c, first, observations, policy)
        goal = a.p.goal + (0.30, 0.54)[j] * (a.destination - a.p.goal)
        up = reachable(law.body, s.q[-1], goal, up)
        d["reads"][-1]["up"] = up
        leg(s, law, first, goal, up, 0.60, 0.90)
    d["drift"] = np.max(
        np.abs(np.array(a.allq[a.load_start :])[:, a.hide] - a.rest[a.hide])
    )
    ids = policy["order"]
    for mode in ("linear", "reverse", "magnitude", "averaged"):
        if len(ids) == 1 or (
            mode == "magnitude" and np.all(np.diff(np.linalg.norm(c[ids], axis=1)) < 0)
        ):
            d["branches"][mode] = {"reuse": "ordered"}
        else:
            finish(copy.deepcopy(s), law, first, d, packet, mode, policy)
    finish(s, law, first, d, packet, "ordered", policy)
    if "early" not in d["branches"]:
        d["branches"]["early"] = {"reuse": "ordered"}


def reachable(body, q, goal, up):
    from fulcrum.motion import endpoint

    for factor in (1.0, 0.75, 0.5, -1.0, -0.5):
        try:
            endpoint(body, q, goal, up * factor)
            return up * factor
        except ValueError:
            pass
    raise ValueError("tilt unreachable")


def trial(root, i, seed, folder=None):
    d = {"seed": seed, "source": list(SOURCES)[i], "branches": {}, "reads": []}
    p = {}
    try:
        b = Sphere(root, i, seed)
        d.update(
            goal=b.goal,
            destination=b.destination,
            turn=b.angle,
            parallel=b.parallel,
            n=b.n,
            path=b.port[: b.spine],
            mass=b.mass,
            chain=b.chain,
            axes=b.axis[b.chain],
        )
        s, law, first = pickup(b, seed, d, p)
        move(s, law, first, d, p)
    except ERRORS as e:
        d["failure"] = str(e)
    if folder:
        (folder / f"{seed}.json").write_text(dump(d) + "\n")
        np.savez_compressed(folder / f"{seed}.npz", **p)
    return d


def job(args):
    d = trial(*args)
    print(
        d["seed"],
        d.get("failure", ""),
        len(d["chain"]),
        len(d["reads"]),
        [
            k + ":" + str(round(1000 * b.get("orientation", -1), 2))
            if "orientation" in b
            else k + ":" + b.get("failure", "shared")
            for k, b in d["branches"].items()
        ],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(
            pool.map(
                job,
                [(root, i, 117000 + 5 * i + j, folder) for i in ARMS for j in range(5)],
            )
        )
