"""Rebuild the exploratory order comparison using the Keel recordings."""

import argparse
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from plumb.rig import Machine

from .policy import decode, observe
from .study import controls


def main(file):
    rows = []
    trials = json.loads(Path("keel/scores.json").read_text())
    with ZipFile(file) as bundle:
        for r in trials:
            seed = r["seed"]
            data = bundle.read(f"measurements/{seed}.npz")
            with np.load(io.BytesIO(data)) as x:
                A, B, gain = observe(x["a"][:1770], x["b"], x["u"][:1770], x["v"])
                np.testing.assert_allclose(gain, x["gain"], rtol=1e-7)
                final, debug = decode(A, B)
                old = controls(A, B)
                assert old["tree"] == x["order"].tolist()
            truth = Machine(seed, r["axes"]).path
            rows.append(
                {
                    "seed": seed,
                    "path": truth.tolist(),
                    "order": final.tolist(),
                    **debug,
                    **old,
                }
            )
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("recordings", type=Path)
    main(ap.parse_args().recordings)
