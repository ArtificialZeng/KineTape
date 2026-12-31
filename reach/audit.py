"""Rebuild the motion measurements from the saved packets without a simulator."""

import json
import sys
from pathlib import Path

import numpy as np

from .score import METHODS, ROOT, load, summary


def joined():
    for row in load():
        seed = row["seed"]
        other = json.loads((ROOT / "rewired" / f"{seed}-shuffle.json").read_text())
        assert other["seed"] == seed
        yield {**row, "shuffle": other}


def replay_report():
    rows = list(joined())
    table = {}
    for k in ("direct", "shuffle"):
        table[k] = {
            metric: summary([r[k][metric] for r in rows])
            for metric in (
                "tip_path",
                "median_distance",
                "port_travel",
                "positive_work",
            )
        }
        table[k].update(
            {metric: sum(r[k][metric] for r in rows) for metric in ("graph", "forced")}
        )
    table["equal_horizon"] = sum(
        r["direct"]["ticks"] == r["shuffle"]["ticks"] for r in rows
    )
    for metric in ("tip_path", "median_distance", "port_travel", "positive_work"):
        ratios = [
            r["direct"][metric] / r["shuffle"][metric]
            for r in rows
            if r["direct"]["ticks"] == r["shuffle"]["ticks"]
        ]
        table[metric] = {
            "ratio": summary(ratios),
            "direct_lower": sum(v < 1 for v in ratios),
        }
    return table


def audit(folder):
    count = 0
    for row in joined():
        for k in (*METHODS, "shuffle"):
            r = row[k]
            f = folder / f"{row['seed']}-{k}.npz"
            with np.load(f, allow_pickle=False) as packet:
                q, u, y = packet["q"], packet["u"], packet["tip"]
                assert len(q) == len(u) + 1 and r["ticks"] == len(u)
                xyz = np.asarray(r["tip"])
                assert len(xyz) == len(y) == len(q[::40])
                assert np.max(abs(y - xyz)) < 0.000050001
                np.testing.assert_allclose(
                    np.maximum(u * np.diff(q, axis=0), 0).sum(), r["positive_work"]
                )
                np.testing.assert_allclose(
                    abs(np.diff(q, axis=0)).sum(), r["port_travel"]
                )
                np.testing.assert_allclose(
                    np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum(), r["tip_path"]
                )
                np.testing.assert_allclose(
                    np.median(np.linalg.norm(xyz - packet["pickup"], axis=1)),
                    r["median_distance"],
                )
                if k == "direct":
                    planned = packet["commands"]
                if k == "shuffle":
                    idx = np.asarray(r["wiring"])
                    assert np.all(idx != np.arange(len(idx)))
                    np.testing.assert_array_equal(np.sort(idx), np.arange(len(idx)))
                    np.testing.assert_array_equal(planned[:, idx], packet["commands"])
                count += 1
    return count


if __name__ == "__main__":
    if len(sys.argv) > 1:
        print(audit(Path(sys.argv[1])), "measured packets checked")
    print(json.dumps(replay_report(), indent=1))
