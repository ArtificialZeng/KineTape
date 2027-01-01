"""Aggregate saved trials without running any dynamics."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest


def win(d, mode="balance"):
    return mode in d and d[mode]["status"] == "stop" and d[mode]["error"] <= 0.001


def summary(rows):
    N = len(rows)
    A = [d for d in rows if "estimate" in d]

    def n(f):
        return sum(int(f(d)) for d in A)

    def stats(f):
        v = [f(d) for d in A]
        return np.percentile(v, [50, 90, 100]).tolist()

    def body(d):
        return (
            all(d[k] == d["estimate"][k] for k in ("parent", "path", "holder"))
            and abs(d["theta"] - d["estimate"]["theta"]) <= 0.01
        )

    out = {
        "N": N,
        "withheld": N - len(A),
        "rank7_three": sum(d["history"][2][2] == 7 for d in rows),
        "max_speed": max(d["speed"] for d in rows),
        "max_alignment": max(d["alignment"] for d in rows),
    }
    if not A:
        return out
    for mode in ("balance", "rigid"):
        count = n(lambda d, mode=mode: win(d, mode))
        out[mode] = {
            "pass_count": count,
            "false_stops": n(
                lambda d, mode=mode: d[mode]["status"] == "stop" and not win(d, mode)
            ),
            "budget": n(lambda d, mode=mode: d[mode]["status"] == "budget"),
            "ci": list(binomtest(count, N).proportion_ci()),
            "error_mm": stats(lambda d, mode=mode: d[mode]["error"] * 1000),
            "steps": stats(lambda d, mode=mode: len(d[mode]["positions"])),
        }
    b = n(lambda d: win(d) and not win(d, "rigid"))
    r = n(lambda d: win(d, "rigid") and not win(d))
    out.update(
        balance_only=b,
        rigid_only=r,
        paired_p=binomtest(b, b + r).pvalue if b + r else 1.0,
        mass_ok=n(lambda d: abs(d["theta"] - d["estimate"]["theta"]) <= 0.01),
        tree=n(lambda d: d["parent"] == d["estimate"]["parent"]),
        path=n(lambda d: d["path"] == d["estimate"]["path"]),
        holder=n(lambda d: d["holder"] == d["estimate"]["holder"]),
        body=n(body),
        joint=n(lambda d: body(d) and win(d)),
        angles_deg=np.percentile([d["degrees"] for d in A], [50, 90, 100]).tolist(),
        mass_error=stats(lambda d: abs(d["theta"] - d["estimate"]["theta"])),
        mass_error_three=np.percentile(
            [abs(d["theta"] - d["history"][2][1]) for d in rows], [50, 90, 100]
        ).tolist(),
        matches=stats(lambda d: len(d["history"])),
        center_mm=stats(
            lambda d: 1000 * np.linalg.norm(np.subtract(d["c"], d["estimate"]["c"]))
        ),
        load_mm=stats(
            lambda d: 1000 * np.linalg.norm(np.subtract(d["p"], d["estimate"]["p"]))
        ),
        prefix_s=stats(lambda d: 1.32 * d["n"]),
        peak_mm=stats(lambda d: d["balance"]["peak"] * 1000),
        length_mm=stats(lambda d: d["balance"]["length"] * 1000),
        max_jump=max(d["jump"] for d in A),
    )
    for m in ("observed", "attached", "shift"):

        def offset(d, key=m):
            s = d["balance"]
            if key == "shift":
                return np.subtract(s["observed"][0], s["attached"][0]) - s["shift"][0]
            return np.subtract(s[key][0], s["positions"][0])

        out[m + "_first_mm"] = stats(lambda d: np.linalg.norm(offset(d)) * 1000)
    assert all(d["balance"]["positions"][0] == d["rigid"]["positions"][0] for d in A)
    return out


if __name__ == "__main__":
    data = json.loads(Path("recoil/scores.json").read_text())
    print(
        json.dumps(
            {
                g: summary([d for d in data if d["group"] == g])
                for g in dict.fromkeys(d["group"] for d in data)
            },
            indent=2,
        )
    )
