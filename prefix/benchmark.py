"""Replay NAD's Franka lift-and-hold CSVs without exposing trial names to work.py."""

import argparse
import csv
import hashlib
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from work import END, START, Reference, crossings

PIN = "88838bce278e381a830a71af83e27dfbb1dac414"
URL = (
    "https://huggingface.co/datasets/frankzydou/NAD/resolve/"
    + PIN
    + "/data/franka/lift_hold/"
)
ANCHORS = ("train/200_001.csv", "train/600_001.csv")
TEST = (6, 1, 1, 6, 3)
KEYS = [
    f"{'test' if i == j else 'train'}/{mass}_{i:03}.csv"
    for mass, j in zip(range(200, 601, 100), TEST)
    for i in range(1, 8)
]
SHA = Path(__file__).with_name("sha256.json")


def prepare(root, download):
    def fetch(key):
        f = root / key
        if not f.exists() and download:
            f.parent.mkdir(parents=True, exist_ok=True)
            tmp = f.with_suffix(".part")
            subprocess.run(
                [
                    "curl",
                    "-fsSL",
                    "--retry",
                    "3",
                    "--max-time",
                    "90",
                    URL + key,
                    "-o",
                    str(tmp),
                ],
                check=True,
            )
            tmp.replace(f)
        return hashlib.sha256(f.read_bytes()).hexdigest()

    with ThreadPoolExecutor(max_workers=4) as pool:
        found = dict(zip(KEYS, pool.map(fetch, KEYS)))
    if SHA.exists():
        if found != json.loads(SHA.read_text()):
            raise ValueError("CSV checksum mismatch")
    else:
        SHA.write_text(json.dumps(found, indent=2) + "\n")


def read(path):
    names = [f"{name}{i}" for name in ("pos", "tau") for i in range(1, 8)]
    with path.open() as file:
        rows = csv.DictReader(file)
        arr = np.array([[float(row[k]) for k in names] for row in rows])
    if not np.isfinite(arr).all():
        raise ValueError("Nonfinite measurement")
    return arr[:, :7], arr[:, 7:]


def replay(root):
    ref = Reference(*(read(root / k) for k in ANCHORS))
    results = []
    for key in KEYS:
        if key in ANCHORS:
            continue
        trial = read(root / key)
        history = list(ref.predict(zip(*trial)))
        truth = {p[0]: p[4] for p in crossings(ref.axis, zip(*trial))}
        complete = END in truth
        for a in history:
            a["remaining"] = truth[END] - truth[a["s"]] if complete else None
        results.append(
            {
                "key": key,
                "grams": int(Path(key).stem.split("_")[0]),
                "complete": complete,
                "start": START in truth,
                "history": history,
            }
        )
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("data", type=Path)
    parser.add_argument("--download", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("traces.json"))
    args = parser.parse_args()
    prepare(args.data, args.download)
    args.output.write_text(
        json.dumps(replay(args.data), allow_nan=False, indent=1) + "\n"
    )
