"""One real pickup per body. Fork only for paired policy comparisons."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS
from glide.drive import DT
from nameless.models import SOURCES
from stranger.batch import dump

from .design import decide, forced, tilt
from .motion import feasible, leg, measure, window
from .pickup import pickup
from .plant import Forest


def assess(s, out, d):
    """All cargo-pose and transmission access is evaluator-only."""
    a = s.b
    b = a.p
    log = np.asarray(b.log)
    assert len(log) == 7601
    yaw = np.unwrap(log[:, 6]) - log[0, 6]
    truth = log[:, 7] - log[0, 7]
    x, y = log[0, 3:5]
    target = np.array([[x, -y], [y, x]]) @ np.array([np.cos(b.angle), np.sin(b.angle)])
    actual = np.array(a.allq[a.load_start :])[:, a.hide] - a.rest[a.hide]
    idle = out["transmission"][out["off"]] == 0
    last = log[-401:]
    d.update(
        yaw_error=max(abs(yaw[-401:] - b.angle)),
        dock_error=np.max(np.linalg.norm(last[:, :3] - b.destination, axis=1)),
        position_error=np.max(np.linalg.norm(last[:, 3:5] - target, axis=1)),
        parking=np.max(abs(actual[-401:, idle]), initial=0.0),
        slip=max(abs(yaw - truth)),
        cost=d["command"] @ d["command"],
        trace=np.column_stack([log[:, :6], yaw, truth, actual])[::40],
    )


def finish(s, law, first, out, d, packet, name, result):
    a = s.b
    d.update(result)
    total = 3.8 - (a.ticks - a.load_start) * DT
    leg(
        s,
        law,
        first,
        a.destination,
        np.zeros(2),
        1.47 if total < 2.0 else 2.22,
        total,
        d["command"],
    )
    packet[name + "_run_q"] = np.array(a.allq[a.load_start :])
    packet[name + "_run_u"] = np.array(a.allu[a.load_start :])
    assess(s, out, d)


def branch(s, law, first, out, packet, name):
    a = s.b
    off = out["off"]
    d = out["branches"][name] = {"reads": []}
    base = window(s)
    try:
        turn = a.p.angle
        up = tilt(first, turn, name == "aligned")
        for i, (progress, duration, total) in enumerate(
            ((0.30, 0.60, 0.90), (0.54, 0.64, 0.94)), 1
        ):
            goal = a.p.goal + progress * (a.destination - a.p.goal)
            up = feasible(law.body, s.q[-1], goal, up, i == 1)
            assert a.aux is None
            leg(s, law, first, goal, up, duration, total)
            now = window(s)
            scale, y = measure(law.body, first, a.ix, off, base, now)
            packet[name + str(i) + "_q"], packet[name + str(i) + "_u"] = now
            result = decide(scale, y, turn)
            actual = np.array(a.allq[a.load_start :])[:, a.hide] - a.rest[a.hide]
            d["reads"].append(
                dict(up=up, scale=scale, y=y, drift=np.max(abs(actual)), **result)
            )
            if "command" in result:
                finish(s, law, first, out, d, packet, name, result)
                return
            if i == 1 and name == "aligned":
                early = out["branches"]["early"] = {"reads": d["reads"].copy()}
                try:
                    finish(
                        copy.deepcopy(s),
                        law,
                        first,
                        out,
                        early,
                        packet,
                        "early",
                        forced(scale, y, turn),
                    )
                except ERRORS as exc:
                    early["failure"] = str(exc)
            up = -0.110 * up / np.linalg.norm(up)
            base = now
        raise ValueError(result["reason"])
    except ERRORS as exc:
        d["failure"] = str(exc)


def trial(root, i, seed, folder=None):
    out = {"source": list(SOURCES)[i], "seed": seed, "branches": {}}
    packet = {}
    try:
        b = Forest(root, i, seed)
        out.update(
            n=b.n,
            goal=b.goal,
            destination=b.destination,
            mass=b.mass,
            turn=b.angle,
            path=b.port[: b.spine],
            truth=b.parents,
            output=b.wheel,
            transmission=b.transmission,
            options=b.n - b.spine,
        )
        s, law, first = pickup(b, seed, out, packet)
        packet["base_q"], packet["base_u"] = window(s)
        branch(copy.deepcopy(s), law, first, out, packet, "aligned")
        if "early" not in out["branches"]:
            out["branches"]["early"] = {"reuse": "aligned"}
        branch(s, law, first, out, packet, "fixed")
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
                len(v.get("reads", [])),
                v.get("failure", v.get("reuse", "")),
                round(v.get("yaw_error", -1) * 1e3, 2),
            )
            for k, v in d["branches"].items()
        ],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    args = [(root, i, 116000 + 5 * i + j, folder) for i in ARMS for j in range(5)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, args))
