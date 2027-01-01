"""Paired comparisons defined in PAIRED.md."""

import json
import math
from pathlib import Path
from statistics import mean, median

from .report import model_pass, summary


def contrast(data, predicate):
    wins = losses = both = neither = 0
    for a, b in data:
        x, y = predicate(a), predicate(b)
        if x and y:
            both += 1
        elif y:
            wins += 1
        elif x:
            losses += 1
        else:
            neither += 1
    n = wins + losses
    p = min(1.0, 2 * sum(math.comb(n, i) for i in range(min(wins, losses) + 1)) / 2**n)
    return {
        "mixed_only": wins,
        "fast_only": losses,
        "both": both,
        "neither": neither,
        "two_sided_exact_sign_p": p,
    }


def compare(rows):
    paired = list(zip(rows[::2], rows[1::2], strict=True))
    assert all(
        a["group"] == "fast"
        and b["group"] == "mixed"
        and all(
            a[k] == b[k] for k in ["seed", "mass", "height", "kind", "path", "actual"]
        )
        for a, b in paired
    )
    out = {
        "delivery": contrast(paired, lambda x: x["passed"]),
        "forecast": contrast(paired, lambda x: model_pass(x["geometry"]["projected"])),
    }
    for key in ("fast", "mixed"):
        r = [x for x in rows if x["group"] == key]
        out[key] = summary(r)
        out[key]["mean_loaded_ticks"] = mean(x["history"][-1]["ticks"] for x in r)
        for name in ("peak_probe", "rms_excursion", "rms_effort"):
            out[key]["median_" + name] = median(x[name] for x in r)
    return out


if __name__ == "__main__":
    data = json.loads(Path(__file__).with_name("paired.json").read_text())
    print(json.dumps(compare(data), indent=2, allow_nan=False))
