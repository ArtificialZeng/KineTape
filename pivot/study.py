"""Simulation, scoring and recording. The controller doesn't import this module."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from weave.policy import reserve

from .body import choose, empty, mounted
from .geometry import fit_lines, load
from .plant import Dock, Sibling
from .policy import policy, probe

GROUPS = [
    ("paired", 2352000, 64),
    ("tip", 2353000, 96),
    ("tree", 2354000, 40),
    ("noise", 2355000, 32),
]


def truth(r):
    m, d = r.modes[0]
    d.qpos[:] = m.qpos0
    mj.mj_forward(m, d)
    points = np.array([d.joint(f"p{j}").xanchor for j in range(r.n)])
    path = []
    j = r.holder
    while j != -1:
        path.insert(0, int(j))
        j = r.parent[j]
    return {
        "theta": r.theta,
        "path": path,
        "parent": r.parent,
        "axes": r.axes,
        "anchors": points,
        "point": r.point,
        "p": r.p,
    }


def evaluate(row, rec, geometry, estimate):
    if rec is not None:
        (P, _c, _h, w), _bias, e = rec
        offset, pivot, err, rank, s = geometry
        mm = (
            np.linalg.norm(np.cross(offset - row["anchors"], row["axes"]), axis=1)
            * 1000.0
        )
        angle = np.rad2deg(np.arccos(np.clip((w * row["axes"]).sum(1), -1.0, 1.0)))
        row.update(
            tree=bool(np.array_equal(row["parent"], P)),
            inferred=P,
            directions=w,
            offsets=offset,
            fitted_point=pivot,
            pivot_mm=1e3 * np.linalg.norm(pivot - row["point"]),
            rank=rank,
            sigma=s[2 * len(P) - 1],
            angular_residual=err,
            center_residual=e,
            mean_line_mm=mm.mean(),
            max_line_mm=mm.max(),
            max_deg=angle.max(),
        )
    if estimate is not None:
        err, theta, path, p, _ax, strength, _ = estimate
        row.update(
            fit=theta,
            measured_path=path,
            arm=p,
            arm_mm=1e3 * np.linalg.norm(p - row["p"]),
            abs_error=abs(theta - row["theta"]),
            correct=path == row["path"] and abs(theta - row["theta"]) <= 0.01,
            residual=err,
            strength=strength,
        )
    return row


def dump(out, name, log, **extra):
    if out:
        fields = {
            "mode": np.concatenate([np.full(len(u), m, np.int8) for m, u, *_ in log]),
            "ends": np.cumsum([len(u) for _, u, *_ in log]),
        }
        for key, values in zip(("u", "q", "att", "a"), zip(*(row[1:] for row in log))):
            fields[key] = np.vstack(values)
        np.savez_compressed(out / (name + ".npz"), **fields, **extra)


def paired(seed, out):
    # The only input that can change the inferred mass is the pivot record.
    r = Sibling(seed, 6, 1.24, 0)
    free = r.play(empty(6))
    r.pickup(125)
    carried = r.play(probe(6)[:835])
    rec = choose(free)
    members = []
    dock_log = []
    for index in (0, 1):
        m = Sibling(seed, 6, 1.24, index)
        # Use another noise RNG so the noise is independent of that
        # already applied to the common observations. Keep the same bias.
        m.sensor = np.random.default_rng(seed + 431092)
        pin = m.dock(mounted(6))
        dock_log.append(m.log[0])
        geo = est = None
        if rec is not None:
            model, bias, _ = rec
            geo = fit_lines(model, free, pin)
            est = load(model, geo, carried, bias)[0]
        members.append(evaluate(truth(m), rec, geo, est))
    dump(out, str(seed), dock_log + r.log)
    return {
        "group": "paired",
        "seed": seed,
        "members": members,
        "hit": all(x.get("correct", False) for x in members),
    }


def evaluate_task(seed, group, out):
    r = Dock(
        seed,
        serial=group != "tree",
        slide=True,
        noise=0.006 if group == "noise" else 0.001,
        encoder_sd=1.0e-6,
    )
    rng = np.random.default_rng(seed + 22026)
    at = int(rng.integers(70, 196))
    shift = rng.uniform(0.006, 0.012)
    state, rec, geo, est, track, trace = policy(
        6, r.goal.copy(), r.dock, r.play, lambda: r.pickup(at, shift)
    )
    row = evaluate(truth(r), rec, geo, est)
    row.update(
        seed=seed,
        group=group,
        state=state,
        goal=r.goal,
        track=track,
        trace=trace,
        drift=r.drift,
        ticks=r.clock,
        hit=False,
        scheduled_tick=at,
        scheduled_shift=shift,
    )
    positions = np.empty((0, 3))
    if r.trip:
        positions = np.vstack([t[1].T[1:] for t in r.trip]) - r.initial
        row.update(
            home=r.home,
            speed=r.speed,
            slip_axis=r.direction,
            route_mm=1e3
            * np.linalg.norm(
                np.diff(np.vstack([np.zeros(3), positions]), axis=0), axis=1
            ).sum(),
            peak_mm=1e3 * np.linalg.norm(positions, axis=1).max(),
            track_mm=positions[::4] * 1e3,
            final=positions[-1],
        )
        # Same free and loaded records, same tree. Remove support equations only.
        model, bias, _ = rec
        free = r.log[1][2:]
        blind = fit_lines(model, free, None)
        # First prefix precedes the first feedback command for every run.
        raw = r.log[2][2:]
        control = {}
        for name, g in [("free", blind), ("both", geo)]:
            trial = load(model, g, raw, bias)[0]
            a = evaluate(truth(r), rec, g, trial)
            control[name] = {
                k: a[k]
                for k in [
                    "correct",
                    "sigma",
                    "rank",
                    "mean_line_mm",
                    "fit",
                    "abs_error",
                    "measured_path",
                ]
            }
        row["prefix"] = control
    if trace:
        mm = 1e3 * np.linalg.norm(positions[-1] - r.goal)
        guard = reserve(r.log[1][2:], est[1], track[-1][0], len(trace))
        row.update(
            error_mm=mm,
            hit=state == "stop" and mm <= 1,
            guard=guard,
            guarded=state == "stop" and trace[-1][2] + guard <= 0.001,
        )
    dump(out, str(seed), r.log, trajectory=positions)
    return row


def simulate(args):
    seed, group, out = args
    return paired(seed, out) if group == "paired" else evaluate_task(seed, group, out)


def convert(x):
    return x.tolist()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, default=1)
    args = p.parse_args()
    if args.out:
        args.out.mkdir(exist_ok=True, parents=True)
    cases = [
        (seed, name, args.out)
        for name, start, count in GROUPS
        for seed in range(start, start + count)
    ]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(simulate, cases))
    for group, fn in [("paired", "pairs"), ("task", "scores")]:
        selection = [r for r in rows if (r["group"] == "paired") == (group == "paired")]
        Path(f"pivot/{fn}.json").write_text(
            json.dumps(
                selection, default=convert, separators=(",", ":"), allow_nan=False
            )
            + "\n"
        )
