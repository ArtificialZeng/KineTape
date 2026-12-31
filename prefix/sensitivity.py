"""Post hoc only. Exclude the duplicated training copy and rotate calibration trials."""

import json
import statistics as st
import sys
from itertools import product
from pathlib import Path

from benchmark import ANCHORS, KEYS, SHA, prepare, read
from score import curve, stops
from work import Reference


def unique():
    hashes = json.loads(SHA.read_text())
    seen = {}
    for key in sorted(KEYS):  # test precedes train
        seen.setdefault(hashes[key], key)
    return list(seen.values())


def measures(group):
    h = curve(group, 0.55)
    return {
        "n": len(group),
        "mass": h["mass"],
        "stops": {
            task: stops(group, "0.08", task) for task in ("threshold", "precision")
        },
    }


def audit(root, original):
    keys = unique()
    base = [r for r in original if r["key"] in keys]
    light = [k for k in keys if k.startswith("train/200_")]
    heavy = [k for k in keys if k.startswith("train/600_")]
    other = [k for k in keys if 200 < int(Path(k).stem[:3]) < 600]
    data = {k: read(root / k) for k in light + heavy + other}
    pairs = []
    for a, b in product(light, heavy):
        if (a, b) == ANCHORS:
            group = [r for r in base if r["key"] in other]
        else:
            ref = Reference(data[a], data[b])
            group = []
            for k in other:
                history = list(ref.predict(zip(*data[k])))
                for h in history:
                    h["remaining"] = None
                group.append(
                    {"key": k, "grams": int(Path(k).stem[:3]), "history": history}
                )
        pairs.append({"light": a, "heavy": b, **measures(group)})
    effects = {}
    for method in pairs[0]["mass"]:
        vals = [p["mass"][method]["mae"] for p in pairs]
        effects[method] = {
            "min": min(vals),
            "median": st.median(vals),
            "max": max(vals),
            "closed_better": sum(
                p["mass"]["closed"]["mae"] < v for p, v in zip(pairs, vals)
            ),
        }
    return {
        "excluded": sorted(set(KEYS) - set(keys)),
        "unique": {**measures(base), "work": curve(base, 0.55)["work"]},
        "interior_summary": effects,
        "interior_pairs": pairs,
    }


if __name__ == "__main__":
    root = Path(sys.argv[1])
    prepare(root, False)
    print(
        json.dumps(
            audit(root, json.loads(Path("traces.json").read_text())),
            default=lambda x: x.item(),
            indent=1,
        )
    )
