"""Branch on different motions only. Every active choice precedes its observation."""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from carried.batch import safe
from choice.plant import deliver
from choice.select import load

from .plant import ROUNDS, Plant
from .policy import EPS, HEIGHT, decide, rank

ARMS = ("blind", "ordered", "active", "all")


def world(z, number):
    truth = z.branch(number)
    ids, p = z.ids, z.press
    cost = (HEIGHT * truth[ids] + p).max(axis=1)
    available = z.w0 > 0
    order = rank(z.initial, ids, p, available)
    order.extend(i for i in np.flatnonzero(available).tolist() if i not in order)
    slots = (2, 3, 4, 6, 9, 12)
    results = {}
    minimum = float("inf")
    distinct = 0

    def branch(k, arms, box, left, history):
        nonlocal minimum, distinct
        pick, bound, _ = decide(box, ids, p)
        # Truth only enters the logger and scorer.
        minimum = min(minimum, float(np.minimum(truth - box[0], box[1] - truth).min()))
        log = {
            "bound_N": bound,
            "pick": int(pick),
            "actual_excess_N": cost[pick] - cost.min(),
        }
        groups = {}
        for arm in arms:
            batch = ()
            if arm != "blind" and k < ROUNDS and (arm == "all" or bound > EPS):
                if arm == "active":
                    agenda = rank(box, ids, p, left)
                else:
                    agenda = [i for i in order if left[i]]
                batch = tuple(sorted(agenda[: slots[k]]))
            groups.setdefault(batch, []).append(arm)
        saved = z.save()
        for batch, subset in groups.items():
            z.restore(saved)
            if batch:
                a = list(batch)
                obs = z.query(k, a)
                nxt = box.copy()
                nxt[0, a] = np.maximum(nxt[0, a], obs[0])
                nxt[1, a] = np.minimum(nxt[1, a], obs[1])
                if np.any(nxt[0] > nxt[1]):
                    raise ValueError("inconsistent bounds")
                remain = left.copy()
                remain[a] = False
                entry = {**log, "split": a, "new": obs.tolist()}
                branch(k + 1, subset, nxt, remain, [*history, entry])
            else:
                quality = z.finish()
                u = load(z.n, (z.plans, p), pick)
                outcome = deliver(
                    (z.m, z.d, z.mem), z.meta, u, z.old.diagonal(), incoming=z.b
                )
                passed = bool(
                    safe(quality)
                    and quality["matched"]
                    and not quality["contaminated"]
                    and safe(outcome)
                    and all(outcome["matches"])
                )
                distinct += 1
                record = {
                    "history": [*history, log],
                    "queries": sum(len(e["split"]) for e in history),
                    "rounds": k,
                    "decision": z.plans[pick].tolist(),
                    "bound_N": bound,
                    "certified": bound <= EPS,
                    "cost_N": cost[pick],
                    "regret_N": cost[pick] - cost.min(),
                    "passed": passed,
                    "exchange": quality,
                    "delivery": outcome,
                }
                for name in subset:
                    results[name] = {
                        **record,
                        "shared": subset[0] if name != subset[0] else None,
                    }

    branch(0, ARMS, z.initial, available, [])
    return {
        "truth": truth.tolist(),
        "optimum": int(cost.argmin()),
        "optimum_N": cost.min(),
        "min_box_margin": minimum,
        "distinct": distinct,
        "results": results,
    }


def case(seed, L=12):
    z = Plant(seed, L)
    item = {
        "seed": seed,
        "L": L,
        "mass": z.meta["mass"],
        "com": z.meta["com"],
        "tips": z.tips.tolist(),
        "w0": z.w0.tolist(),
        "initial": z.initial.tolist(),
        "candidates": len(z.plans),
        "worlds": [],
    }
    if len(z.plans):
        item["worlds"] = [world(z, j) for j in [0, 1]]
    return item


def summary(cases):
    worlds = [w for r in cases for w in r["worlds"]]
    report = {
        "pairs": len(cases),
        "empty": [r["seed"] for r in cases if not r["worlds"]],
        "min_box_margin": min(w["min_box_margin"] for w in worlds),
        "distinct": sum(w["distinct"] for w in worlds),
    }
    for arm in ARMS:
        rows = [w["results"][arm] for w in worlds]
        qs = [r["queries"] for r in rows]
        report[arm] = {
            "certified": sum(r["certified"] for r in rows),
            "passed": sum(r["passed"] for r in rows),
            "both": sum(r["passed"] and r["certified"] for r in rows),
            "regret_within_budget": int(sum(r["regret_N"] <= EPS for r in rows)),
            "exact": int(sum(r["regret_N"] < 1e-9 for r in rows)),
            "mean_regret_N": np.mean([r["regret_N"] for r in rows]),
            "max_regret_N": max(r["regret_N"] for r in rows),
            "mean_bound_N": np.mean([r["bound_N"] for r in rows]),
            "max_bound_N": max(r["bound_N"] for r in rows),
            "mean_hold_N": np.mean([r["delivery"]["held_N"] for r in rows]),
            "max_certificate_violation_N": max(
                [0.0] + [r["regret_N"] - r["bound_N"] for r in rows]
            ),
            "queries": sum(qs),
            "mean_queries": np.mean(qs),
            "no_query": qs.count(0),
            "mean_positive_J": np.mean([r["exchange"]["positive_J"] for r in rows]),
            "peak_speed": max(r["exchange"]["peak_speed"] for r in rows),
        }

    def seq(w):
        return [e["split"] for e in w["results"]["active"]["history"][:-1]]

    plans = [[seq(w) for w in r["worlds"]] for r in cases if r["worlds"]]
    report.update(
        different_sequence=sum(a != b for a, b in plans),
        redirected=sum(any(i != j for i, j in zip(a, b)) for a, b in plans),
        length_changed=sum(len(a) != len(b) for a, b in plans),
    )
    return report


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(exist_ok=True, parents=True)
    cases = []
    with ProcessPoolExecutor(4) as pool:
        for r in pool.map(case, range(78000, 78024)):
            cases.append(r)
            print(
                r["seed"],
                r["candidates"],
                [
                    (
                        w["results"]["active"]["queries"],
                        w["results"]["active"]["passed"],
                    )
                    for w in r["worlds"]
                ],
                flush=True,
            )
            (dest / "cases.json").write_text(
                json.dumps(cases, separators=(",", ":")) + "\n"
            )
    (dest / "summary.json").write_text(json.dumps(summary(cases), indent=2) + "\n")
