"""Generate the offline paired decision explorer from the screened cohort."""

import json
from pathlib import Path


def package(row):
    payload = []
    for w in row["worlds"]:
        runs = {}
        for arm in ["prior", "one", "slope"]:
            z = w["results"][arm]
            runs[arm] = [
                z["support"],
                z["actual_N"],
                z["delivery"]["held_N"],
                z["regret_N"],
            ]
        runs["swap"] = [
            None,
            w["best_N"] + w["swapped_regret_N"],
            None,
            w["swapped_regret_N"],
        ]
        payload.append([runs, w["best_N"], w["best"], [round(v) for v in w["truth"]]])
    return [
        row["seed"],
        row["eligible"],
        row["com"],
        row["candidates"],
        row["shared_mean_floor_N"],
        payload,
    ]


if __name__ == "__main__":
    root = Path(__file__).parent
    rows = json.loads((root / "data/screen.json").read_text())
    data = json.dumps(list(map(package, rows)), separators=(",", ":"))
    page = (root / "viewer.html.in").read_text().replace("__RECORDS__", data)
    (root.parent / "results/choice.html").write_text(page)
