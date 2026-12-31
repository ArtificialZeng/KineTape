"""Paired continuations from a shared prefix. No hidden state in the policy API."""

import copy
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .policy import Policy
from .sense import Limits
from .sim import Bench

SHAPES = ("chain", "fork", "forest", "branch", "slides", "flat")


def limits(noise):
    return Limits(rho=noise * 2e-6, alpha=noise * 1.0e-6)


def frame(f):
    return {"q": f.q, "R": f.R, "p": f.p, "u": f.u}


def observed(b, pi):
    return {
        "rest": frame(pi.f0),
        "samples": [frame(f) for f in pi.frames],
        "tips": b.goal.tips,
        "goal": b.goal.points,
    }


def inspect(b, pi):
    if pi.body is None:
        return {}
    truth = b.truth
    model = pi.body
    labels = set(model.labels) == set(truth["edges"])
    out = {
        "labels": model.labels,
        "graph": labels,
        "identified": pi.count,
        "gain_error": float(max(abs(model.gains / truth["gains"] - 1))),
    }
    if pi.fit is not None:
        a, h, _ = pi.fit.intervals(np.eye(2 * b.n))
        theta = np.r_[truth["mass"], truth["stiff"]]
        out.update(
            physical_lo=a,
            physical_hi=h,
            parameter_miss=float(
                np.maximum(0.0, np.maximum(a - theta, theta - h)).max()
            ),
            mass_mae=float(np.mean(abs((a + h)[: b.n] / 2 - theta[: b.n]))),
            spring_mae=float(np.mean(abs((a + h)[b.n :] / 2 - theta[b.n :]))),
        )
    return out


def fork(b):
    branch = copy.copy(b)
    branch.d = copy.copy(b.d)
    branch.audit = copy.copy(b.audit)
    branch.frames = b.frames.copy()
    branch.movement = b.movement.copy()
    branch.rng = copy.deepcopy(b.rng)
    return branch


def run(b, pi, actions, capture=False, compare=False):
    out = {"actions": actions, "passed": False, "executed": False}
    other = None
    try:
        while True:
            a = pi.next()
            if compare and other is None and a.info["phase"] == "discriminate":
                # Share every identical action and observation. Branch only when
                # the next acquisition is actually needed.
                alt = copy.deepcopy(pi)
                alt.mode = "random"
                other, _, _ = run(fork(b), alt, actions.copy())
            actions.append(a.info)
            if a.command is None:
                out["stop"] = a.info["phase"]
                break
            if a.feed is None:
                pi.frames.append(b.move(a.command))
                continue
            if max(abs(a.feed)) > 85:
                raise RuntimeError("holding command limit")
            # The policy is now committed. Truth and reference arms are audit only.
            p, true = b.exact(a.command)
            A, _ = pi.body.forces(a.command, pi.body.forward(a.command))
            prior = A @ pi.fit.mid
            out.update(
                executed=True,
                command=a.command,
                feed=a.feed,
                nominal=b.metric(p),
                effort_error=float(max(abs(a.feed - true))),
                prior_error=float(max(abs(prior - true))),
            )
            b.move(a.command, a.feed)
            out["settled"] = b.metric(b.positions(b.d))
            out["prior_hold"] = b.coast(prior)
            out["hold"] = b.coast(a.feed, True)
            out["stop"] = "committed"
            break
    except (RuntimeError, ValueError) as err:
        out["stop"] = str(err)
    out.update(inspect(b, pi))
    out.update(
        probes=len(pi.frames),
        seconds=float(b.d.time),
        travel=b.travel,
        positive_work=b.work,
        peak=b.peak,
        max_q=b.maxq,
        static_error=b.worst_static,
        movement=b.movement,
    )
    if out["stop"] == "committed":
        info = actions[-1]
        out["bounds_valid"] = bool(
            out["effort_error"] <= info["bound"] + 1e-9
            and out["nominal"] <= info["reach"] + 1e-9
        )
        out["passed"] = bool(
            out["bounds_valid"]
            and info["certified"]
            and out["graph"]
            and out["parameter_miss"] <= 1e-8
            and out["static_error"] <= b.limits.hold
            and out["max_q"] <= 1.05
            and out["peak"] <= 85.0
            and out["hold"]["worst_goal"] <= b.limits.reach
        )
    trajectory = None
    if capture:
        out["observations"] = observed(b, pi)
        trajectory = {"seed": b.seed, "frames": b.frames}
    return out, trajectory, other


def case(config):
    seed, n, shape, noise = config
    b = Bench(seed, n, shape, limits(noise))
    b.record()
    pi = Policy(b.sample(), b.goal.tips, b.goal.points, b.limits)
    start = b.metric(b.positions(b.d))
    out, trajectory, other = run(b, pi, [], True, noise == 1)
    data = {
        "seed": seed,
        "n": n,
        "shape": shape,
        "noise": noise,
        "start": start,
        "truth": b.truth,
        "active": out,
    }
    if noise == 1:
        data["random"] = other
        if n in (6, 10):
            s = Bench(seed, n, shape)
            alt = Policy(s.sample(), s.goal.tips, s.goal.points, s.limits, "serial")
            data["serial"] = run(s, alt, [])[0]
    return data, trajectory


def dump(d):
    def encode(v):
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
        raise TypeError(type(v))

    return json.dumps(d, default=encode, separators=(",", ":"), allow_nan=False)


def summary(rows):
    def report(cases):
        completed = [r for r in cases if "hold" in r]

        def quant(key, values):
            if len(values):
                s[key] = {
                    "min": float(np.min(values)),
                    "median": float(np.median(values)),
                    "mean": float(np.mean(values)),
                    "max": float(np.max(values)),
                }

        s = {
            "n": len(cases),
            "graph": sum(r.get("graph", False) for r in cases),
            "after_two": sum(r.get("identified") == 2 and r["graph"] for r in cases),
            "passed": sum(r["passed"] for r in cases),
            "completed": len(completed),
            "counts": {
                k: sum(r["probes"] == k for r in cases)
                for k in sorted({r["probes"] for r in cases})
            },
            "stops": {
                t: sum(r["stop"] == t for r in cases)
                for t in sorted({r["stop"] for r in cases})
            },
            "all_bounds": sum(r["bounds_valid"] for r in completed),
            "prior_within": sum(
                r["prior_hold"]["worst_goal"] <= 0.002 for r in completed
            ),
            "hold_within": sum(r["hold"]["worst_goal"] <= 0.002 for r in completed),
        }
        for k in [
            "gain_error",
            "parameter_miss",
            "mass_mae",
            "spring_mae",
            "static_error",
            "probes",
            "seconds",
            "positive_work",
            "travel",
            "peak",
            "effort_error",
            "prior_error",
            "nominal",
        ]:
            quant(k, [r[k] for r in cases if k in r])
        for k in ["hold", "prior_hold"]:
            quant(k, [r[k]["worst_goal"] for r in completed])
        return s

    result = {}
    for noise in sorted({x["noise"] for x in rows}):
        entries = [x for x in rows if x["noise"] == noise]
        result[f"active_{noise}"] = report([x["active"] for x in entries])
        if noise == 1:
            result["random"] = report([x["random"] or x["active"] for x in entries])
            result["shared"] = sum(x["random"] is None for x in entries)
            result["serial"] = report([x["serial"] for x in entries if "serial" in x])
            result["matched"] = report([x["active"] for x in entries if "serial" in x])
    return result


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    configs = [
        (83000 + 8 * i + j, 5 + j, shape, 1)
        for i, shape in enumerate(SHAPES)
        for j in range(8)
    ]
    configs += [
        (84000 + 2 * i + j, 6 + j * 4, shape, 10)
        for i, shape in enumerate(SHAPES)
        for j in range(2)
    ]
    rows = []
    with ProcessPoolExecutor(4) as pool:
        for data, path in pool.map(case, configs):
            a = data["active"]
            print(
                data["seed"],
                data["shape"],
                a["stop"],
                a["probes"],
                a["passed"],
                flush=True,
            )
            rows.append(data)
            if data["n"] == 10 and data["noise"] == 1:
                (dest / f"trace-{data['seed']}.json").write_text(dump(path) + "\n")
            with (dest / "episodes.jsonl").open("a" if len(rows) > 1 else "w") as f:
                f.write(dump(data) + "\n")
    (dest / "summary.json").write_text(json.dumps(summary(rows), indent=2) + "\n")
