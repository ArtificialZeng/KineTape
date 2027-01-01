"""Summarize the prospective two-channel run with its post-hoc scale audit."""

import json
import math
from pathlib import Path

from .report import commands, distribution, paired, report


def summarize(rows):
    enriched = []
    for r in rows:
        if "v" not in r:
            enriched.append(r)
            continue
        speed = math.hypot(*r["v"][:2])
        enriched.append(
            dict(r, tilt_deg=math.degrees(0.65 * speed), shear_mm=85 * speed)
        )
    summary = report(enriched)
    del summary["first"], summary["extension"]
    summary["mass_per_anchor_error_pct"] = summary.pop("mass_error_pct")
    summary["I_per_anchor_error_pct"] = summary.pop("I_error_pct")
    summary["max_ratio_pct_min_med_max"] = distribution(
        r["max_ratio_pct"] for r in rows if "max_ratio_pct" in r
    )
    equal = [r.get("equal", {}).get("result") for r in rows]
    final = [r["final"] for r in rows]
    summary["equal_assumed"] = commands(equal)
    summary["discordant"] = paired(equal, final, ("equal", "recovered"))
    return summary


if __name__ == "__main__":
    print(
        json.dumps(
            summarize(json.loads(Path(__file__).with_name("blind.json").read_text())),
            indent=2,
            allow_nan=False,
        )
    )
