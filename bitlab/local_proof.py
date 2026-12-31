"""Tight worst-case threshold for a shared, instantaneous local decision rule."""

import json

import numpy as np

from .check import ROOT, require
from .controller import DATA, guard, local_guard

WANTED = np.eye(65, dtype=bool)[:, 1:][:, np.arange(64) % 8 != 7]


def summarize(fast, gap):
    # Each environment must choose exactly the intended subset among all 56.
    threshold = 0.550 + 0.032 * fast
    flags = local_guard(gap, fast)
    margins = (gap - threshold) * np.where(WANTED, -1, 1)
    return dict(
        total=int(np.prod(gap.shape[:2])),
        correct=int((flags == WANTED).all(-1).sum()),
        multi=int((flags.sum(-1) > 1).sum()),
        min_signed_margin_m=float(margins.min()),
        robust_19mm=int((margins > 0.019).all(-1).sum()),
    )


def worlds(a):
    """Convert a [world,lane,local cap,...,rank] tensor to global cases."""
    rows = np.zeros((65, 8), dtype=int)
    for i in range(64):
        rows[i + 1, i // 8] = 1 + i % 8
    return a[:, np.arange(8), rows]


def expand(a):
    return worlds(a).reshape(len(a), 65, 56)


def closest(a, b):
    x = np.sort(a)
    y = np.sort(b)
    idx = np.searchsorted(x, y)
    return float(min(np.abs(x[idx - 1] - y).min(), np.abs(x[idx % len(x)] - y).min()))


def curve(gaps, commands, use_input):
    # A positive location is the unique follower of the capped vehicle.
    # Local cases 0..8 cover every possible input to a follower.
    positive = np.broadcast_to(np.arange(9)[:, None] == 1 + np.arange(7), (27, 8, 9, 7))
    rows = []
    for t in range(33):
        bits = commands[(t - 1) // 4] if t and use_input else np.zeros((8, 7), int)
        x = gaps[:, :, :, t, :]
        delta = []
        for bit in np.unique(bits):
            which = bits[:, None, :] == bit
            a = x[which & positive]
            b = x[which & ~positive]
            delta.append(closest(a, b))
        rows.append(min(delta))
    return rows


def early_stop():
    cases = json.loads((DATA / "early.json").read_text())
    require(len(cases) == 65, "incomplete early stop data")
    for h, case in enumerate(cases):
        require(case["label"] == h and case["command"] == guard(h), "incorrect command")
        require(
            [v > 0 for v, _ in case["trials"]] == [h % 8 != 0, False, False],
            "unexpected contact",
        )
    trials = np.array([r["trials"] for r in cases])
    require(
        np.isfinite(trials).all() and np.all(trials >= 0), "invalid stop measurements"
    )
    return dict(
        with_contacts=(trials[:, :, 0] > 0).sum(0).tolist(),
        fleet_approach_m=trials[:, :, 1].mean(0).tolist(),
    )


def transfer(gaps, fast):
    with np.load(DATA / "transfer-stop.npz") as f:
        c, x, second = f["contacts"], f["travel"], f["gaps"]
    require(
        c.shape == x.shape == (36, 8, 9, 3) and second.shape == gaps.shape,
        "transfer table",
    )
    require(
        np.isfinite(x).all() and (x > 0).all() and (c >= 0).all(), "transfer entries"
    )
    delta = float(np.max(abs(second - gaps)))
    require(np.isfinite(delta), "invalid distances")
    summ = summarize(fast, expand(second))
    collisions = worlds(c).sum(axis=2) > 0
    travel = worlds(x).sum(axis=2)
    return dict(
        selector=summ,
        largest_gap_difference_m=delta,
        with_contacts=collisions.sum(axis=(0, 1)).tolist(),
        fleet_approach_m=travel.mean(axis=(0, 1)).tolist(),
        contacts_by_layout=collisions.sum(1).tolist(),
        product_masks_per_layout=9**8,
        product_contact_free=[
            sum(int(np.prod((c[i, :, :, j] == 0).sum(1))) for i in range(36))
            for j in range(3)
        ],
    )


def report():
    with np.load(DATA / "single.npz") as f:
        g = f["gaps"]
    with np.load(DATA / "local.npz") as f:
        obs = f["samples"]
    with np.load(ROOT / "results/shared_speeds.npz") as f:
        bits = f["schedule"].reshape(24, 8, 8)[:, :, 1:]
    require(g.shape == (27, 8, 9, 33, 7) and obs.shape == (75, 65, 2, 56), "gap table")
    require(
        np.array_equal(expand(g[:, :, :, 32, :]), obs[:27, :, 1, :]), "grid mismatch"
    )
    require(
        np.array_equal(expand(g[:, :, :, 0, :]), obs[:27, :, 0, :]),
        "initial gap mismatch",
    )
    no = curve(g, bits, False)
    with_bit = curve(g, bits, True)
    summaries = {
        name: summarize(bits[7].reshape(56), obs[indices, :, 1])
        for name, indices in [
            ("grid", slice(0, 27)),
            ("earlier_layouts", slice(27, 51)),
            ("two_read_holdout", slice(51, None)),
        ]
    }
    with np.load(DATA / "unseen.npz") as f:
        require(
            f["seeds"].tolist() == [74] * 24 + [73] * 4 + [75] * 4 + [76] * 4,
            "wrong assignments",
        )
        require(
            f["gaps"].shape == (36, 8, 9, 7) and f["fast"].shape == (36, 8, 7),
            "new layout dimensions",
        )
        require(
            np.isin(f["fast"], [0, 1]).all() and (f["fast"][:24] == bits[7]).all(),
            "commands",
        )
        gaps = f["gaps"]
        fast = f["fast"].reshape(-1, 1, 56)
        for seed in [74, 73, 75, 76]:
            mask = f["seeds"] == seed
            summaries["new_seed_" + str(seed)] = summarize(
                f["fast"][mask].reshape(-1, 1, 56), expand(f["gaps"][mask])
            )
    # A concrete boundary case in the unseen split. Capped ID 60, follower ID 61.
    reading = float(expand(gaps)[26, 61, 53])
    require(
        fast[26, 0, 53] == 0
        and local_guard(reading, 0)
        and not local_guard(reading + 0.019, 0),
        "boundary case",
    )
    # Midpoint of the tight grid pair rounded to 0.1 mm. This comparator
    # is an additional retrospective baseline, evaluated at the same tick.
    plain = {}
    for name, a in [("development", obs[:, :, 1]), ("new", expand(gaps))]:
        flags = a < 0.5664
        margins = (a - 0.5664) * np.where(WANTED, -1, 1)
        plain[name] = dict(
            correct=int((flags == WANTED).all(-1).sum()),
            robust_19mm=int((margins > 0.019).all(-1).sum()),
        )
    positive, negative = obs[26, 52, 1, 45], obs[2, 38, 1, 34]
    require(WANTED[52, 45] and not WANTED[38, 34], "opposite labels")
    require(
        negative - positive == max(no)
        and bits[7].ravel()[45] == 1
        and bits[7].ravel()[34] == 0,
        "gap witnesses",
    )
    delta = obs[:, :, 0] - obs[:, :, 1]
    two = delta > 0.12
    with np.load(DATA / "drops.npz") as f:
        peak = expand(f["drops"])
    return dict(
        no_input_separation_m=no,
        with_bit_separation_m=with_bit,
        no_input_radius_sup_mm=500 * max(no),
        with_bit_radius_sup_mm=500 * max(with_bit),
        ratio=max(with_bit) / max(no),
        summaries=summaries,
        gap_only_566_4_mm=plain,
        indistinguishable_pair_m=[float(positive), float(negative)],
        counterexample_gap_m=reading,
        early_stop=early_stop(),
        transfer=transfer(gaps, fast),
        two_gap_success=int((two == WANTED).all(-1).sum()),
        two_gap_worst_signed_margin_m=float(
            ((delta - 0.12) * np.where(WANTED, 1, -1)).min()
        ),
        peak_success_on_first_51=int(((peak > 0.165) == WANTED).all(-1).sum()),
    )


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
