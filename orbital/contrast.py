"""Paired sign test and checks on predicted pulse size."""

import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest


def summarize(rows):
    data = [r for r in rows if "axes" in r]
    out = {"attempts": len(rows), "paired": len(data)}
    pulse = np.array([r["axes"] for r in data])
    norms = np.linalg.norm(pulse, axis=-1)
    out["no_pulse"] = int((norms[:, 0] == 0).sum())
    out["max_norm_difference"] = float(abs(np.diff(norms, axis=1)).max())
    gain = np.array([r["gain_mm"] for r in data])
    out["max_gain_difference_mm"] = float(abs(np.diff(gain, axis=1)).max())
    out["median_predicted_mm"] = float(np.median(gain))
    for arm in ["along", "across", "still"]:
        out[arm] = {
            key: np.quantile([r[arm][key] for r in data], [0.5, 0.9, 1.0]).tolist()
            for key in data[0][arm]
        }
    for key in ["radial_mm", "mm"]:
        delta = np.array([r["along"][key] - r["across"][key] for r in data])
        wins = int((delta > 0).sum())
        losses = int((delta < 0).sum())
        out[key] = {
            "wins": wins,
            "losses": losses,
            "p": binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
            "median_paired_difference": float(np.median(delta)),
        }
    return out


if __name__ == "__main__":
    print(
        json.dumps(
            summarize(
                json.loads(Path(__file__).with_name("direction.json").read_text())
            ),
            indent=2,
        )
    )
