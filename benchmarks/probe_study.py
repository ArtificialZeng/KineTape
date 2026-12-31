"""Rebuild, search and stress the two trajectory-based count codes."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.distance import cdist, pdist

from examples.probe_motion import (
    ROOT,
    SLOTS,
    H,
    N,
    T,
    library,
    readings,
    run,
    save_scene,
    schedule,
    shared_schedule,
    speeds,
    without_feedback,
)
from kinetape.probe import design

from .check_probes import verify


def summary(ref, observations, radius):
    distances = np.rint(cdist(observations, ref, "hamming") * SLOTS).astype(int)
    nearest = distances.min(1)
    unique = (distances == nearest[:, None]).sum(1) == 1
    right = unique & (np.diag(distances) == nearest)
    accepted = unique & (nearest <= radius)
    return dict(
        exact=int(np.all(observations == ref, axis=1).sum()),
        nearest_correct=int(right.sum()),
        ties=int((~unique).sum()),
        nearest_wrong=int((unique & ~right).sum()),
        accepted_correct=int((accepted & right).sum()),
        false_accepts=int((accepted & ~right).sum()),
        rejected=int((~accepted).sum()),
    )


def stats(table):
    d = np.rint(pdist(table, "hamming") * SLOTS).astype(int)
    return dict(
        unique=len(np.unique(table, axis=0)),
        minimum=int(d.min()),
        colliding_pairs=int((d == 0).sum()),
    )


def additive(y):
    delta = y[1:65] - y[0]
    return np.stack([y[0] + delta[list(h)].sum(axis=0) for h in H])


def ideal(a):
    return np.stack([32 - a[:, list(h)].sum(1, dtype=int) for h in H])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", type=Path, required=True, help="fresh output directory"
    )
    parser.add_argument("--workers", type=int, default=5)
    parser.add_argument(
        "--stress",
        action="store_true",
        help="also simulate 20 parameter or design variants",
    )
    parser.add_argument(
        "--cache", type=Path, help="reuse trusted local scratch simulation files"
    )
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    if out.resolve() == (ROOT / "results").resolve():
        raise ValueError("Use a scratch directory to preserve the published records")
    if args.cache:
        args.cache.mkdir(parents=True, exist_ok=True)

    def simulate(key, sch, **params):
        file = args.cache / f"{key}.npz" if args.cache else None
        if file and file.exists():
            with np.load(file, allow_pickle=False) as z:
                if not np.array_equal(z["schedule"], sch):
                    raise ValueError("schedule mismatch")
                return z["states"], int(z["calls"])
        v, calls = run(sch, workers=args.workers, **params)
        if file:
            np.savez(file, states=v, calls=calls, schedule=sch)
        return v, calls

    def write(name, x):
        (out / f"{name}.json").write_text(json.dumps(x, separators=(",", ":")) + "\n")

    report = {}
    for name, base, gap, sch, n, local, radius in [
        ("shared", "share0.7", 0.7, shared_schedule(), 65, 9, 3),
        ("probe", "base74", 0.85, schedule(74), 2081, 37, 1),
    ]:
        shared = name == "shared"
        states, calls = simulate(base, sch, gap=gap)
        v = speeds(states)
        candidates, m = library(v, grid=not shared)
        opt = design(
            candidates[:n], m[:, 0].astype(int), m[:, 3], batch=500 if shared else 350
        )
        chosen = m[list(opt.columns)]
        ticks = chosen[:, 1].astype(int)
        th = chosen[:, 2].round(5)
        all_counts = readings(v, th, ticks)
        y = all_counts[:n]
        if not np.array_equal(y, candidates[:n, list(opt.columns)]):
            raise ValueError("rounded thresholds crossed a velocity")
        book = dict(
            schedule=sch.tolist(),
            hypotheses=H[:n],
            counts=y.tolist(),
            thresholds=th.tolist(),
            sample_ticks=ticks.tolist(),
            seed=74,
        )
        write(name + "_book", book)
        solo = without_feedback(sch, gap)
        np.savez_compressed(
            out / f"{name}_speeds.npz",
            following=v[:, :local],
            isolated=solo,
            schedule=sch,
        )
        off = (solo[:, :, np.arange(SLOTS), ticks - 1] > th).astype(int)
        isolated = np.stack(
            [off[0].sum(0) + (off[1] - off[0])[list(h)].sum(0) for h in H]
        )
        if shared:
            write("shared_solo", isolated[:65].tolist())
        save_scene(states, [19] if shared else [19, 36], 98, out / f"{name}_scene.json")
        result = verify(name, out)
        result.update(
            search_columns=len(m),
            active_pairs=opt.active_pairs,
            cart_ticks_for_all_pairs=calls,
            independent_full_cart_ticks=len(H) * T * N,
            min_center_gap_over_local_cases_m=float(
                (-np.diff(states[..., 0], axis=3)).min()
            ),
            max_abs_lateral_deviation_m=float(
                np.abs(states[..., 1] - 0.8 * np.arange(8)[:, None, None, None]).max()
            ),
        )
        report[name] = result
        per_slot = np.array(
            [np.argmax(np.where(m[:, 0] == t, m[:, 3], -1)) for t in range(SLOTS)]
        )
        fixed = readings(v, np.full(SLOTS, 0.6), np.full(SLOTS, 4))
        result["baselines"] = {
            tag: stats(tab[:n])
            for tag, tab in [
                ("no_range_feedback", isolated),
                ("max_margin", candidates[:, per_slot]),
                ("end_tick_060", fixed),
                ("ideal", ideal(sch)),
                ("optimized", y),
            ]
        }
        if not shared:
            calibrated = additive(y)
            result["predictions"] = {
                tag: dict(**stats(tab), **summary(tab, y, radius))
                for tag, tab in [
                    ("ideal", ideal(sch)),
                    ("no_range_feedback", isolated),
                    ("calibrated_additive", calibrated),
                ]
            }
            residual = (calibrated != y).any(1)
            result["nonadditive_pairs"] = [
                h for h, changed in zip(H, residual) if changed
            ]
        else:
            result["two_fault_extension"] = stats(all_counts)
        print(name, "verified", opt.distance, flush=True)
        if not args.stress:
            continue
        variants = {}
        all_y = [y]
        for key, values in [
            ("cap", [0.46, 0.50, 0.479, 0.481]),
            ("gap", [round(gap - 0.04, 2), round(gap + 0.04, 2)]),
            ("scale", [0.9, 1.1]),
        ]:
            for value in values:
                label = key + str(value)
                cache_key = ("shared" if shared else "") + label
                if cache_key == "sharedgap0.66":
                    cache_key = "share0.66"
                changed, _ = simulate(cache_key, sch, **{"gap": gap, key: value})
                test = readings(speeds(changed), th, ticks)[:n]
                variants[label] = summary(y, test, radius)
                all_y.append(test)
        result["stress"] = variants
        np.savez_compressed(
            out / f"{name}_stress.npz",
            names=["nominal", *variants],
            counts=np.stack(all_y),
        )
        sweep = {}
        values = [0.66, 0.7, 0.75, 0.8] if shared else [73, 74, 75, 76]
        for value in values:
            actions = sch if shared else schedule(value)
            prefix = "share" if shared else "base"
            alt, _ = simulate(
                prefix + str(value), actions, gap=value if shared else gap
            )
            alt_v = speeds(alt)
            cols, meta = library(alt_v, grid=not shared)
            if len(np.unique(meta[:, 0])) != SLOTS:
                sweep[str(value)] = {"feasible": False}
                continue
            option = design(
                cols[:n],
                meta[:, 0].astype(int),
                meta[:, 3],
                batch=500 if shared else 350,
            )
            sweep[str(value)] = dict(
                feasible=True,
                ideal=stats(ideal(actions)[:n]),
                fixed=stats(
                    readings(alt_v, np.full(SLOTS, 0.60), np.full(SLOTS, 4))[:n]
                ),
                tuned=stats(cols[:n, list(option.columns)]),
            )
        result["sweep"] = sweep
    (out / "probe_report.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
