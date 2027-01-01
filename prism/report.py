"""Count complete quartets, budget decisions, physical fits and matched diagnostic errors."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import binomtest

from cove.report import groups

BASE = Path(__file__).parent
MODES = ("main", "short")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def stats(z, scale=1):
    if not z:
        return None
    return np.percentile(np.asarray(z) * scale, [50, 95, 100]).tolist()


def summary(data, mode):
    units = groups(data)
    passed = sum(all(r[mode]["success"] for r in g) for g in units)
    logs = [r[mode] for r in data]
    done = [s for s in logs if "final" in s]
    fit = {}
    for n, key in enumerate(("skipped", "measured")):
        u = [s for s in logs if s["queries"] == n and "fraction_error" in s]
        fit[key] = {
            "fits": len(u),
            "payload_fraction": stats([s["fraction_error"] for s in u]),
            "max_stroke_mm": stats([s["stroke_error"] for s in u], 1000),
            "max_relative_mass": stats([s["mass_error"] for s in u]),
        }
    return {
        "draws": len(units),
        "passed": passed,
        "ci95": list(binomtest(passed, len(units)).proportion_ci()),
        "runs": len(data),
        "outcomes": Counter(s["reason"] for s in logs),
        "opens": sum(s["queries"] for s in logs),
        "clipped_frames": sum(s.get("sat", 0) for s in logs),
        "return_bits": sum(s.get("bits", 0) * s["queries"] for s in logs),
        "allocation": {
            layout: Counter(
                str(r[mode].get("bits", "refuse"))
                for r in data
                if r["layout"] == layout
            )
            for layout in sorted({r["layout"] for r in data})
        },
        "seconds": stats([s["seconds"] for s in logs if "seconds" in s]),
        "terminal_mm": stats([s["final"] for s in done], 1000),
        "physical": fit,
    }


def inference(data):
    u = [r for r in data if "parent" in r["inference"]]
    return {
        "inputs": len(data),
        "stable": len(u),
        "tree_and_site": sum(
            r["inference"]["parent"] == r["parent_ref"]
            and r["inference"]["site"] == r["site_ref"]
            for r in u
        ),
        "exact_frame": sum(r["inference"]["event"] == r["event_ref"] for r in u),
        "ticks": stats([abs(r["inference"]["event"] - r["event_ref"]) for r in u]),
        "drive_delays": sum(r["inference"]["delay"] == r["delay_ref"] for r in u),
        "max_prefix_gap": max(r["inference"].get("gap", 0) for r in data),
    }


def audit(data, key):
    v = [r[key] for r in data if "errors" in r.get(key, {})]
    e = [x for s in v for x in s["errors"]]
    return {
        "completed": len(v),
        "legal_sites": len(e),
        "mm": stats(e, 1000),
        "within": sum(x <= 0.001 for x in e),
        "all_sites": sum(max(s["errors"]) <= 0.001 for s in v),
        "same_link": sum(s["same_link"] <= 0.001 for s in v),
        "same_link_mm": stats([s["same_link"] for s in v], 1000),
        "tube_failures": sum(s["tube"] > 0.020 for s in v),
        "gain": stats([s["gain"] for s in v]),
    }


def report(data):
    out = {}
    for noise, key in [(1, "regular"), (10, "stress")]:
        d = [r for r in data if r["noise"] == noise]
        out[key] = {"inference": inference(d)}
        for tree, kind in enumerate(["quartets", "trees"]):
            sub = [r for r in d if (r["layout"] == "tree") == tree]
            out[key][kind] = {m: summary(sub, m) for m in MODES}
        for variant in ("active", "passive"):
            out[key][variant] = audit(d, variant)
    return out


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
