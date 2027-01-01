"""Hidden MuJoCo evaluator. No simulation state enters skate.policy."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from pivot import policy as previous
from pivot.body import choose, empty
from pivot.study import convert, truth

from .plant import Testbed
from .policy import carry, decide

GROUPS = [
    ("tip", 2361000, 96),
    ("steady", 2362000, 40),
    ("fork", 2363000, 80),
    ("random", 2364000, 40),
]


def audit(r, state, info, mode, files):
    truth_row = truth(r)
    mu = r.modes[2][0].body_mass.sum() * r.theta * (1 - r.theta)
    row = {
        "state": state,
        "ticks": r.clock,
        "guide": "normal" in info,
        "hit": False,
        "events": info.get("events", []),
        "predictions": info.get("predictions", []),
        "trace": info.get("trace", []),
        "track": info.get("track", []),
    }
    if info.get("rec") is not None:
        model = info["rec"][0]
        row.update(tree=np.array_equal(model[0], r.parent), parents=model[0])
    if "geo" in info:
        offsets, p, *_ = info["geo"]
        row["line_mm"] = (
            1.0e3
            * np.linalg.norm(
                np.cross(offsets - truth_row["anchors"], r.axes), axis=1
            ).mean()
        )
        if row["guide"]:
            row.update(
                normal=info["normal"],
                omega=info["omega"],
                point=p,
                normal_deg=np.rad2deg(
                    np.arccos(min(1.0, abs(info["normal"] @ r.normal_end)))
                ),
                pivot_mm=np.linalg.norm(p - r.point) * 1.0e3,
                latch_speed=r.latch_speed,
            )
    if info.get("body") is not None:
        _, theta, path, p, axis, *_ = info["body"]
        row.update(
            fit=theta,
            measured_path=path,
            abs_error=abs(theta - r.theta),
            correct=path == truth_row["path"] and abs(theta - r.theta) <= 0.01,
        )
        if "spring" in info:
            gamma, k, at, amp, _ = info["spring"]
            jump = info["events"]
            row.update(
                gamma=gamma,
                k=k,
                at=at,
                offset=amp * axis,
                axis=axis,
                shift=amp,
                gamma_error=abs(gamma * mu / r.damp - 1),
                k_error=abs(k * mu / r.stiff - 1),
                onset_error=abs(at - r.at),
                first_mm=1.0e3 * np.linalg.norm(amp * axis - r.direction * r.shift),
            )
            if jump:
                row.update(
                    change_mm=1.0e3
                    * np.linalg.norm(jump[0][1] * axis - r.direction * r.jump),
                    lag_error=abs(jump[0][0] - r.second),
                )
            row["detected"] = (
                len(jump) == 1 and row["change_mm"] <= 1 and row["lag_error"] <= 5
            )
    if r.second is not None:
        row.update(second=r.second, initial_speed=r.speed)
        row["at_stop"] = (
            np.linalg.norm(r.trip[-1][1][:, -1] - r.initial - r.goal) * 1.0e3
        )
        # A new 200 ms open-loop hold. No observations return to the policy.
        r.play(np.tile(r.command, (100, 1)))
        hold = np.linalg.norm(r.trip[-1][1].T - r.initial - r.goal, axis=1) * 1.0e3
        row.update(hold=hold, mm=hold.max(), hit=state == "stop" and hold.max() <= 1.0)
    if r.trip:
        positions = np.vstack([v.T[1:] for _, v in r.trip]) - r.initial
        row["distances"] = np.round(
            np.linalg.norm(positions - r.goal, axis=1) * 1.0e3, 5
        )
        files[mode + "_trajectory"] = positions
    # Save all chunks. Within one seed share identical command/sensor chunks.
    chunks = []
    for code, u, q, R, a in r.log:
        values = np.column_stack([u, q, R, a])
        name = next(
            (
                k
                for k, v in files.items()
                if k.startswith("part")
                and v.shape == values.shape
                and np.array_equal(v, values)
            ),
            None,
        )
        if name is None:
            name = f"part{len(files)}"
            files[name] = values
        chunks.append((code, name))
    row["chunks"] = chunks
    return row


def finish(r, info, update):
    model, bias, _ = info["rec"]
    state, trace = carry(
        model,
        info["body"],
        info["spring"],
        info["obs"],
        info["cmd"],
        r.goal,
        info["V"],
        info["omega"],
        r.act,
        info,
        bias,
        update,
    )
    info.update(trace=trace)
    return state, info


def case(args):
    group, seed, out = args
    files = {}
    r = Testbed(seed, group)
    row = truth(r)
    mu = r.modes[2][0].body_mass.sum() * r.theta * (1 - r.theta)
    row.update(
        seed=seed,
        group=group,
        goal=r.goal,
        lever=r.lever,
        at=r.at,
        first=r.shift,
        lag=r.lag,
        change=r.jump,
        normal=r.normal,
        true_gamma=r.damp / mu,
        true_k=r.stiff / mu,
    )
    free = r.play(empty(6))
    rec = choose(free)
    use_alternative = group in ("fork", "random")
    if use_alternative:
        other = deepcopy(r)
    state, info = decide(
        free, rec, 6, r.goal.copy(), r.act, r.guide, r.attach, "prepare"
    )
    row.update(score=info.get("score"), needed=info.get("need"))
    if state == "ready":
        if group in ("tip", "steady"):
            backup = deepcopy(r)
            before = info.copy()
        state, info = finish(r, info, True)
        if group in ("tip", "steady"):
            frozen, alternative = finish(backup, before, False)
            row["frozen"] = audit(backup, frozen, alternative, "frozen", files)
            # Exactly shared data until the first feedback response.
            assert backup.second == r.second
            idx = next(i for i, z in enumerate(r.log) if z[0] == 2 and len(z[1]) == 455)
            assert all(
                np.array_equal(a, b)
                for a, b in zip(backup.log[idx][1:], r.log[idx][1:])
            )
    row["adaptive"] = audit(r, state, info, "adaptive", files)
    if use_alternative:
        row["always" if row["needed"] else "never"] = "adaptive"
        other_arm = "never" if row["needed"] else "always"
        if rec is not None:
            st, details = decide(
                free,
                rec,
                6,
                other.goal.copy(),
                other.act,
                other.guide,
                other.attach,
                other_arm,
            )
            row[other_arm] = audit(other, st, details, other_arm, files)
        else:
            row[other_arm] = "adaptive"
    else:
        row.setdefault("frozen", "adaptive")
        old = Testbed(seed, group)
        st, rec2, _geo, body, track, trace = previous.policy(
            6, old.goal.copy(), old.dock, old.act, old.attach
        )
        row["pivot"] = audit(
            old,
            st,
            {"rec": rec2, "body": body, "track": track, "trace": trace},
            "pivot",
            files,
        )
    if out:
        np.savez_compressed(out / f"{seed}.npz", **files)
    return row


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, default=1)
    args = p.parse_args()
    if args.out:
        args.out.mkdir(exist_ok=True, parents=True)
    cases = [
        (name, seed, args.out)
        for name, start, count in GROUPS
        for seed in range(start, start + count)
    ]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(case, cases))
    Path("skate/scores.json").write_text(
        json.dumps(rows, default=convert, separators=(",", ":"), allow_nan=False) + "\n"
    )
