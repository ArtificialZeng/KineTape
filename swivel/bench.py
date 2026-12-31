"""One causal prefix and three ways to choose the next loaded motion."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS
from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .design import BUDGET, common, decision, next_motion, posterior
from .motion import read, shift
from .pickup import pickup
from .plant import Bearing

MODES = ("active", "fixed", "uniform")


def sample(s, law, first, tare, command, history, d, packet, key):
    enc, y, new, Q, U = read(s, law, first, tare)
    packet[key + "_q"] = Q
    packet[key + "_u"] = U
    history.append((command, y))
    d.append(
        {
            "cmd": command,
            "measured": enc,
            "turn": y,
            "offset": new,
            "fits": posterior(len(enc), history),
        }
    )


def assess(s, out, d):
    """All true pose and port accesses are confined to evaluation."""
    a = s.b
    b = a.p
    log = np.asarray(b.log)
    last = log[-401:]
    yaw = np.unwrap(log[:, 6]) - log[0, 6]
    truth = (log[:, 7] - log[0, 7]) * b.gain[b.wheel]
    x, y = log[0, 3:5]
    target = np.array([[x, -y], [y, x]]) @ np.array([np.cos(b.angle), np.sin(b.angle)])
    actual = np.array(a.allq[a.origin0 :])[:, a.hide] - a.rest[a.hide]
    force = np.array(a.allu[a.origin0 :])[:, a.hide]
    idle = out["off"] != b.wheel
    d.update(
        yaw_error=max(abs(yaw[-401:] - b.angle)),
        dock_error=np.max(np.linalg.norm(last[:, :3] - b.destination, axis=1)),
        position_error=np.max(np.linalg.norm(last[:, 3:5] - target, axis=1)),
        parking=np.max(abs(actual[-401:, idle]), initial=0.0),
        slip=max(abs(yaw - truth)),
        effort=float(np.sum(force**2) * DT),
        travel=float(np.sum(abs(np.diff(actual[::20], axis=0)))),
        trace=np.column_stack([log[:, :6], yaw, truth, actual])[::40],
    )


def branch(s, plan, law, first, tare, history, out, packet, name):
    a = s.b
    n = int(a.hide.sum())
    turn = a.p.angle
    prev = history[0][0]
    d = out["branches"][name] = {"readings": []}
    try:
        x = next_motion(n, turn, history, name)
        if np.max(abs(x - prev)) > 0.85:
            raise ValueError("step too large")
        shift(s, plan, prev, x, 1440, 0.45)
        sample(s, law, first, tare, x, history, d["readings"], packet, name + "2")
        finish, index, gain, r = decision(n, turn, history)
        d.update(second_radius=r, extra=bool(r > BUDGET), planned=finish)
        if np.max(abs(finish)) > 1.0:
            raise ValueError("travel bound")
        shift(s, plan, x, finish, 2400, 0.94)
        final = finish
        if r > BUDGET:
            sample(
                s, law, first, tare, finish, history, d["readings"], packet, name + "3"
            )
            final, index, gain, r = decision(n, turn, history)
        d.update(drive=out["off"][index], gain=gain, radius=r, final=final)
        if r > BUDGET:
            raise ValueError("remaining uncertainty")
        if np.max(abs(final)) > 1.0:
            raise ValueError("travel bound")
        shift(s, plan, finish, final, 2320, 0.72)
        d["cost"] = sum(
            float(z @ z) for z in (prev, x - prev, finish - x, final - finish)
        )
        packet[name + "_ring_u"] = np.asarray(a.allu[a.origin0 + 1440 :])[:, a.hide]
        packet[name + "_ring_q"] = np.asarray(a.allq[a.origin0 + 1441 :])[:, a.hide]
        assess(s, out, d)
    except ERRORS as exc:
        d["failure"] = str(exc)


def trial(root, i, seed, folder=None):
    out = {"source": list(SOURCES)[i], "seed": seed, "branches": {}}
    packet = {}
    try:
        b = Bearing(root, i, seed)
        out.update(
            n=b.n,
            goal=b.goal,
            destination=b.destination,
            mass=b.mass,
            turn=b.angle,
            path=b.port[: b.spine],
            truth=b.parents,
            output=b.wheel,
            ratio=b.gain[b.wheel],
            options=b.n - b.spine,
        )
        s, law, first, plan, tare = pickup(b, seed, out, packet)
        a = s.b
        a.begin = len(s.u)
        a.origin0 = a.ticks
        x = np.full(len(out["off"]), common(b.angle))
        shift(s, plan, x * 0.0, x, 1440, 0.45)
        packet["common_u"] = np.asarray(a.allu[a.origin0 :])
        packet["common_q"] = np.asarray(a.allq[a.origin0 :])
        readings = out["readings"] = []
        history = []
        sample(s, law, first, tare, x, history, readings, packet, "first")
        for name in MODES:
            branch(
                copy.deepcopy(s),
                plan,
                law,
                first,
                tare,
                history.copy(),
                out,
                packet,
                name,
            )
    except ERRORS as exc:
        out["failure"] = str(exc)
    if folder:
        np.savez_compressed(folder / f"{seed}.npz", **packet)
        (folder / f"{seed}.json").write_text(dump(out) + "\n")
    return out


def job(args):
    d = trial(*args)
    print(
        d["seed"],
        d.get("failure", ""),
        [
            (
                k,
                b.get("failure", ""),
                b.get("drive") == d.get("output"),
                b.get("extra"),
                round(b.get("yaw_error", -1) * 1e3, 2),
                round(b.get("cost", -1), 3),
                round(b.get("effort", -1), 2),
            )
            for k, b in d["branches"].items()
        ],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    args = [(root, i, 115000 + 5 * i + j, folder) for i in ARMS for j in range(5)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, args))
