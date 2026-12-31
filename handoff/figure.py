"""Plot the first eligible decision against its measured endpoint error."""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def plot():
    records = [
        json.loads(s) for s in (ROOT / "data" / "paired.jsonl").read_text().splitlines()
    ]
    summary = json.loads((ROOT / "data" / "summary.json").read_text())
    rows = []
    for r in records:
        if r["previous"]["stop"] == "open-loop":
            d = next(a for a in r["attempts"] if "allow" in a)
            rows.append(
                (r["seed"], d["width"], d["score"] * 1000, r["previous"]["hold"] * 1000)
            )
    img = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 554" width="1120" height="554" font-family="Arial, sans-serif"><rect width="1120" height="554" rx="14" fill="#f3f7fa"/>'
    ]

    def label(x, y, s, size=14, color="#36546c", anchor="start", weight=400):
        img.append(
            f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" font-size="{size}" font-weight="{weight}">{s}</text>'
        )

    def line(x1, y1, x2, y2, c="#d6e1e9", dash="0"):
        img.append(
            f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="1.2" stroke-dasharray="{dash}"/>'
        )

    label(
        38, 40, "Which signal tracks the error at the goal?", 28, "#17334c", weight=700
    )
    label(
        38,
        68,
        "29 original launches   /   Same measured peak error on both vertical axes, in mm   /   Log scales",
        16,
    )
    for j, (title, key) in enumerate(
        [
            ("Effort uncertainty", "width_spearman"),
            ("Task sensitivity in mm", "sensitivity_spearman"),
        ]
    ):
        left = 94 + 536 * j
        right = left + 416

        def y(v):
            return 458 - 328 * (math.log10(v) + 3.3) / 4

        lo, hi = (-4.0, -1.0) if j == 0 else (-3.0, 0.15)

        def x(v, left=left, lo=lo, hi=hi):
            return left + 416 * (math.log10(v) - lo) / (hi - lo)

        label(left, 112, title, 19, "#17334c", weight=700)
        label(
            right,
            112,
            "Spearman  " + format(summary[key], ".3f"),
            16,
            "#00746c",
            "end",
            600,
        )
        for v in [0.001, 0.01, 0.1, 1, 2]:
            line(
                left,
                y(v),
                right,
                y(v),
                "#bf5d38" if v == 2 else "#d6e1e9",
                "5 3" if v == 2 else "0",
            )
            label(left - 12, y(v) + 5, str(v), 14, anchor="end")
        for e in range(math.ceil(lo), math.floor(hi) + 1):
            line(x(10**e), 130, x(10**e), 458)
            label(x(10**e), 482, f"{10**e:g}", anchor="middle")
        if j:
            line(x(0.6), 130, x(0.6), 458, "#377ac6", "5 3")
            label(x(0.6) - 6, 151, "0.6", 13, "#377ac6", "end")
        for seed, w, s, v in rows:
            h = x(s if j else w)
            k = y(v)
            color = "#c7522b" if v > 0.002 * 1000 else "#047c76"
            assert left <= h <= right and 130 <= k <= 458, (seed, h, k)
            img.append(
                f'<circle cx="{h}" cy="{k}" r="6" fill="{color}" fill-opacity=".78" stroke="white" stroke-width="1.3"><title>{seed} / {v:.4f} mm</title></circle>'
            )
    label(40, 528, "Green   Within 2 mm", 15, "#047c76", weight=600)
    label(250, 528, "Orange   Missed 2 mm", 15, "#c7522b", weight=600)
    label(500, 528, "Blue line   Extra sensing above 0.6 mm", 15, "#377ac6", weight=600)
    label(1085, 528, "KineTape   /   12", 15, anchor="end")
    img.append("</svg>")
    (ROOT.parent / "docs" / "handoff.svg").write_text("\n".join(img))


if __name__ == "__main__":
    plot()
