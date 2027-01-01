"""Build a standalone bilingual viewer using recorded trajectories."""

import argparse
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent


def traces(row, source):
    b = np.array(row["radial"])
    J = np.array(row["J"])
    axis = J @ row["axes"][1]
    axis /= np.linalg.norm(axis)
    keys = ["along", "across", "still"]
    result = {"id": row["seed"], "peak": row["gain_mm"][0], "arms": []}
    with np.load(source / f"{row['seed']}.npz", allow_pickle=False) as data:
        index = np.r_[np.arange(0, 2220, 10), 2219]
        for arm in keys:
            X = data[arm + "_truth"]
            Y = data[arm + "_prediction"]
            err = (Y - X) @ b * 1000
            np.testing.assert_allclose(abs(err[-1]), row[arm]["radial_mm"], atol=1.0e-9)
            result["arms"].append(
                [
                    row[arm]["radial_mm"],
                    row[arm]["travel_mm"],
                    np.round(err[index], 4).tolist(),
                    np.round(
                        ((X[index] - X[0]) @ np.stack([b, axis]).T) * 1000, 4
                    ).tolist(),
                ]
            )
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("records", type=Path)
    args = parser.parse_args()
    rows = json.loads((HERE / "direction.json").read_text())
    dataset = [traces(row, args.records) for row in rows if "axes" in row]
    template = (HERE / "template.html").read_text()
    target = HERE.parent / "results" / "orbital.html"
    target.write_text(
        template.replace(
            "__TRACES__", json.dumps(dataset, allow_nan=False, separators=(",", ":"))
        )
    )


if __name__ == "__main__":
    main()
