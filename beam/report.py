"""Report draw-level outcomes and explicitly conditional body-level diagnostics."""

import json
from collections import Counter
from pathlib import Path
from statistics import median

from cove.report import groups

BASE = Path(__file__).resolve().parent
MODES = ("task", "fine", "as_fine", "dense", "stationary", "range", "precise", "force9")


def rows():
    return json.loads((BASE / "scores.json").read_text())


def result(r, m):
    fail = {"success": False, "reason": r["decision"]}
    if m == "force9":
        if r.get("fixed") == "shared":
            return r["task"]
        return r.get(m, {"success": False, "reason": "unavailable"})
    if m == "as_fine":
        a = r.get("task", fail)
        if a["success"] and max(a["placement"], a["final"]) > 0.0005:
            return {**a, "success": False, "reason": "tight miss"}
        return a
    return r.get(m, fail)


def count(samples):
    return {
        "n": len(samples),
        "median": median(samples) if samples else None,
        "min": min(samples, default=None),
        "max": max(samples, default=None),
    }


def summary(data):
    units = groups(data)
    group = {
        "bodies": len(data),
        "draws": len(units),
        "prefix_s": Counter(int(r["prefix"]) for r in data),
        "decision": Counter(r["decision"] for r in data),
        "exits": Counter(
            r["history"][-1]["state"] if "history" in r else "refuse" for r in data
        ),
        "event": sum(r.get("event") == r["event_ref"] for r in data),
        "structure": sum(
            r.get("site") == r["site_ref"] and r.get("parent") == r["parent_ref"]
            for r in data
        ),
        "early_breach": sum(r.get("early", 0) > 0.020 for r in data),
    }

    def pass_list(m):
        return [all(result(r, m)["success"] for r in g) for g in units]

    for m in MODES:
        if m not in ("task", "force9") and data[0]["layout"] != "far":
            continue
        x = [result(r, m) for r in data]
        pulses = [a for a in x if a.get("reads")]
        full = [a for a in x if "split" in a]
        both = Counter(
            zip(
                pass_list("as_fine" if m == "fine" else "task"),
                pass_list(m),
                strict=True,
            )
        )
        rec = {
            "success": sum(pass_list(m)),
            "reference_only": both[True, False],
            "method_only": both[False, True],
            "reasons_by_body": Counter(a["reason"] for a in x),
            "placement_mm": count([1000 * a["placement"] for a in full]),
            "end_mm": count([1000 * a["final"] for a in full]),
            "tube_mm": count([1000 * a["tube"] for a in full]),
            "total_s": count([a["seconds"] for a in full]),
            "fraction_error": count(
                [a["fraction_error"] for a in x if "fraction_error" in a]
            ),
        }
        if pulses:
            rec.update(
                readings=count([a["reads"] for a in pulses]),
                planned=count([a["planned"] for a in pulses]),
                stops=Counter(a["stop"] for a in pulses),
                fallback=sum(a["feasible"] is False for a in pulses),
                covers=sum(a["covers"] for a in pulses),
                at_stop_mm=count([1000 * a["at_stop"] for a in pulses]),
                at_stop_in_tol=sum(a["at_stop"] <= a["tol"] for a in pulses),
                stop_s=count([a["scan_ticks"] / 400 for a in pulses]),
                information_s=count(
                    [
                        (9 if m == "force9" else r["prefix"])
                        + result(r, m)["scan_ticks"] / 400
                        for r in data
                        if result(r, m).get("reads")
                    ]
                ),
            )
        group[m] = rec
    if data[0]["layout"] == "far":
        pairs = [
            (r["task"], r["fine"])
            for r in data
            if r.get("task", {}).get("reads") and r.get("fine", {}).get("reads")
        ]
        group["tighter"] = {
            "n": len(pairs),
            "more_reads": sum(b["reads"] > a["reads"] for a, b in pairs),
            "different_tick": sum(a["scan_ticks"] != b["scan_ticks"] for a, b in pairs),
            "later": sum(a["scan_ticks"] < b["scan_ticks"] for a, b in pairs),
        }
        group["twins_stop_apart_s"] = count(
            [
                abs(a["task"]["scan_ticks"] - b["task"]["scan_ticks"]) / 400
                for a, b in units
                if all(r.get("task", {}).get("reads") for r in (a, b))
            ]
        )
    return group


def report(data):
    return {
        f"{layout}_{noise}": summary(
            [r for r in data if r["noise"] == noise and r["layout"] == layout]
        )
        for noise in (1, 10)
        for layout in ("far", "side", "any")
    }


if __name__ == "__main__":
    print(json.dumps(report(rows()), indent=2, allow_nan=False))
