"""Export a single inferred body for arbitrary motor commands in the browser."""

import json
import sys
from pathlib import Path

import numpy as np

from .infer import fit
from .policy import propose
from .rig import Machine
from .study import align


def export(filename):
    row = json.loads(Path(__file__).with_name("scores.json").read_text())[5]
    assert row["seed"] == 241905
    with np.load(filename) as data:
        c = propose(fit(data["empty"]), data["loaded"], row["height"])
        f = c.model
        assert np.allclose(c.q, data["command_proposed"], rtol=0, atol=2.0e-8)
        q = data["queries"]
        q0 = data["start"]
    # Evaluation only. Align a single coordinate convention at home.
    r = Machine(row["seed"], len(row["path"]))
    a = f.order
    w = r.W[a]
    p = r.V[a] + np.cross(w, r.home)
    O, _, _ = align(f.P, f.W, f.up, p, w)
    return {
        "P": (f.P @ O).tolist(),
        "W": (np.linalg.det(O) * f.W @ O).tolist(),
        "oracleP": p.tolist(),
        "oracleW": w.tolist(),
        "order": a.tolist(),
        "samples": q[:, a].tolist(),
        "hold": c.q[a].tolist(),
        "start": q0[a].tolist(),
        "true_motion": [[(x - r.home).tolist(), R.tolist()] for x, R in map(r.pose, q)],
    }


if __name__ == "__main__":
    print(json.dumps(export(sys.argv[1]), indent=2, allow_nan=False))
