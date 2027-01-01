"""Secondary diagnostic on estimated geometry. Bounded errors replace Gaussian noise here."""

import json
from statistics import median

from .bound import allowance_needed, fixed_pose
from .policy import HMAX, HMIN
from .report import rows


def profile(data):
    output = {}
    for noise in (1, 10):
        # Far twins have the same sensing opportunity. Use one member per draw.
        samples = [
            r
            for r in data
            if r["noise"] == noise
            and r["layout"] == "far"
            and r["kind"] == "light"
            and "radius" in r.get("guided", {})
        ]
        need = [
            allowance_needed(
                20, 1, HMIN, HMAX, 1000 * r["guided"]["ideal_radius"] - 12 / HMAX, 4
            )
            for r in samples
        ]
        summary = {
            "draws": len(samples),
            "min_allowance_mm_median": median(need),
            "feasible_by_allowance_mm": {
                str(b): sum(x <= b for x in need) for b in (0, 12, 20)
            },
        }
        for m in ("guided", "plain", "line", "corner"):
            risk = []
            for r in samples:
                v = r[m]
                risk.append(
                    fixed_pose(
                        20,
                        HMIN,
                        HMAX,
                        v["radius"] * 1000,
                        v["projection"],
                        v["alignment"],
                        4,
                    )
                )
            summary[m] = {
                "median_mm": median(risk),
                "at_most_1mm": sum(x <= 1 for x in risk),
            }
        output[str(noise)] = summary
    return output


if __name__ == "__main__":
    print(json.dumps(profile(rows()), indent=2))
