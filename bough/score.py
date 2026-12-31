"""Report full-tree reconstruction separately from task success."""

import json
from math import comb
from pathlib import Path
from statistics import median

import numpy as np

from .stroke import close

ROOT = Path(__file__).resolve().parent
KEYS = ("cut", "random", "weak", "all", "quiet")


def load():
    return [json.loads(f.read_text()) for f in sorted((ROOT / "data").glob("*.json"))]


def relation(parents):
    n = len(parents)
    edges = np.zeros((n, n), bool)
    for i, j in enumerate(parents):
        if j >= 0:
            edges[j, i] = True
    return close(edges)


def row(d):
    r = {"seed": d["seed"]}
    if "truth" in d:
        tree = relation(d["truth"])
        S = tree | tree.T | np.eye(d["n"], dtype=bool)
        r.update(
            support=sorted(d.get("ports", [])) == sorted(d["path"]),
            order=d.get("order") == d["path"],
            direct=d.get("direct_parent") == d["truth"],
            tree=d.get("parents") == d["truth"],
            comparable=np.array_equal(d.get("seen"), S),
        )
        if "off" in d:
            depth = S[np.ix_(d["path"], d["off"])].sum(0)
            r["depth"] = np.array_equal(depth, d["depth"])
        if "direct" in d:
            r["false_ancestor"] = int((d["direct"] & ~tree).sum())
            r["missing_ancestor"] = int((tree & ~np.array(d["direct"])).sum())
            r["ancestors"] = int(tree.sum())
    r["ready"] = d.get("ready", False)
    r["sufficient"] = d.get("sufficient", False)
    r["pickup"] = d.get("pickup", 1) <= 0.002
    r["mass"] = "estimate" in d and abs(d["estimate"] - d["mass"]) <= 0.05 * d["mass"]
    r["prefix"] = r.get("order", False) and r["pickup"] and r["mass"]
    r["accept"] = r["ready"] and r["sufficient"]
    for key in KEYS:
        b = d.get("branches", {}).get(key, {})
        count = len(b.get("mask", []))
        success = (
            count > 0
            and len(b.get("scan_rms", [])) == count
            and max(b["scan_rms"]) <= 0.02
            and min(b["scan_range"]) >= 0.15
        )
        delivery = r["prefix"] and b.get("error", 1) <= 0.005
        a = {
            "count": count,
            "delivery": delivery,
            "tracking": success,
            "joint": success and delivery,
            "error": b.get("error"),
            "miss": b.get("x_miss"),
            "failure": b.get("failure"),
        }
        if "H" in b:
            res = np.array(b["y"]) - np.array(b["H"]) @ b["truth"]
            a["residual"] = float(np.linalg.norm(res[d["use"]]))
        if key == "all":
            r["trim_delivery"] = r["prefix"] and b.get("robust", 1) <= 0.005
        r[key] = a
    return r


def discordance(rows, ref):
    wins = sum(r["cut"]["joint"] and not r[ref]["joint"] for r in rows)
    losses = sum(r[ref]["joint"] and not r["cut"]["joint"] for r in rows)
    n = wins + losses
    p = min(1.0, 2 * sum(comb(n, j) for j in range(min(wins, losses) + 1)) / 2**n)
    return {"win": wins, "loss": losses, "tied": len(rows) - n, "two_sided": p}


def group(rows):
    out = {}
    for k in KEYS:
        v = [r[k] for r in rows]
        errors = [a["error"] * 1.0e3 for a in v if a["error"] is not None]
        res = [a["residual"] for a in v if "residual" in a]
        out[k] = {
            key: sum(a[key] for a in v)
            for key in ("count", "tracking", "delivery", "joint")
        }
        out[k].update(
            credited=sum(a["count"] for a in v if a["joint"]),
            scored=len(errors),
            median_mm=median(errors) if errors else None,
            max_mm=max(errors, default=None),
            within_effort_budget=sum(x <= 0.009 for x in res),
            residual_n=len(res),
        )
    out["trim_delivery"] = sum(r.get("trim_delivery", False) for r in rows)
    return out


def score(data):
    rows = list(map(row, data))
    keys = (
        "support",
        "order",
        "direct",
        "tree",
        "comparable",
        "depth",
        "ancestors",
        "false_ancestor",
        "missing_ancestor",
        "pickup",
        "mass",
        "prefix",
        "ready",
        "sufficient",
        "accept",
    )
    table = {k: sum(r.get(k, 0) for r in rows) for k in keys}
    ok = [r for r in rows if r["accept"]]
    table.update(
        n=len(rows),
        policy=group(ok),
        forced=group(rows),
        contrasts={k: discordance(ok, k) for k in ("weak", "random")},
        results=rows,
    )
    return table


if __name__ == "__main__":
    print(json.dumps(score(load()), indent=2))
