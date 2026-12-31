"""Compute exact product counts and verify the mapping from masks to decisions."""

import json
import math

import numpy as np

from .check import ROOT, require
from .controller import DATA, local_guard


def summarize(gap, fast, contacts, travel):
    shape = (8, 256, 3)
    require(gap.shape == (8, 256, 7) and fast.shape == (8, 7), "unexpected input")
    require(contacts.shape == travel.shape == shape, "missing runs")
    require(np.isfinite(gap).all() and (gap > 0).all(), "invalid measurements")
    require(np.isfinite(travel).all() and (travel > 0).all(), "invalid travel")
    require(contacts.dtype.kind in "ui" and (contacts >= 0).all(), "invalid contacts")
    caps = (np.arange(256)[:, None] >> np.arange(8)) & 1
    edges = caps[:, :-1] > caps[:, 1:]
    guarded = local_guard(gap, fast[:, None, :])
    margins = (gap - (0.550 + 0.032 * fast[:, None, :])) * np.where(edges, -1, 1)
    hits = contacts > 0

    def product(success):
        return math.prod(map(int, success.sum(axis=1)))

    ok = (guarded == edges).all(axis=-1)
    sets = [len(np.unique(g, axis=0)) for g in guarded]
    patterns = math.prod(sets)
    uniform = travel.mean(axis=1).sum(axis=0)
    return dict(
        lane_inputs=8 * 256,
        lane_continuations=8 * 256 * 3,
        masks=256**8,
        boundary_matches=product(ok),
        lane_boundary_mismatches=int((~ok).sum()),
        worst_signed_margin_m=float(margins.min()),
        distinct_commands_by_lane=sets,
        distinct_commands=patterns,
        bits_to_index_commands=(patterns - 1).bit_length(),
        max_guards=int(guarded.sum(-1).max(axis=1).sum()),
        mean_guards=float(guarded.sum(-1).mean(axis=1).sum()),
        lanes_with_contacts=hits.sum((0, 1)).tolist(),
        masks_without_contact=[product(~hits[:, :, j]) for j in range(3)],
        mean_approach_m=uniform.tolist(),
        uniform_penalty_recovered=float(
            (uniform[1] - uniform[2]) / (uniform[0] - uniform[2])
        ),
        ordinary_contact_disagreements=int((hits[:, :, 0] != edges.any(1)).sum()),
        min_travel_gain_over_all_m=float(
            (travel[:, :, 1] - travel[:, :, 2]).min(1).sum()
        ),
    )


def report():
    with np.load(ROOT / "results/shared_speeds.npz") as z:
        fast = z["schedule"][7].reshape(8, 8)[:, 1:]
    with np.load(DATA / "multiple.npz") as z:
        gap, hits, travel = (z[k] for k in ("gaps", "contacts", "travel"))
    res = summarize(gap, fast, hits, travel)
    # Independent 64-body runs for all one-cap and no-cap restrictions.
    singles = json.loads((DATA / "early.json").read_text())
    require(len(singles) == 65, "single-cap cross-check missing")
    for label, row in enumerate(singles):
        masks = np.zeros(8, dtype=int)
        if label:
            masks[(label - 1) // 8] = 1 << ((label - 1) % 8)
        counts, distances = np.array(row["trials"]).T
        require(
            np.array_equal(hits[np.arange(8), masks].sum(0) > 0, counts > 0),
            "single-cap contacts",
        )
        require(
            np.max(np.abs(travel[np.arange(8), masks].sum(0) - distances)) < 1e-9,
            "single-cap travel",
        )
    common = json.loads((DATA / "multi-floor.json").read_text())
    require(
        len(set(row["mask"] for row in common)) == len(common) == 16,
        "incomplete multiple caps",
    )
    error = 0
    for row in common:
        masks = list(int(row["mask"], 16).to_bytes(8, "little"))
        counts, distances = np.array(row["trials"]).T
        require(
            np.array_equal(hits[np.arange(8), masks].sum(0) > 0, counts > 0),
            "multi-cap contacts",
        )
        error = max(
            error, float(np.max(np.abs(travel[np.arange(8), masks].sum(0) - distances)))
        )
        actions = local_guard(gap[np.arange(8), masks], fast)
        require(
            [int(lane * 8 + i + 1) for lane, i in zip(*np.nonzero(actions))]
            == row["guarded_ids"],
            "multi-cap decisions",
        )
    require(error < 1e-9, "multi-cap travel")
    res["multi_floor_contacts"] = (
        (np.array([row["trials"] for row in common])[:, :, 0] > 0).sum(0).tolist()
    )
    res["multi_floor_max_travel_delta_m"] = error
    return res


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
