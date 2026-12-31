"""Post-hoc inspection of the largest accepted carrier effort residual.

Use no additional actions and no labels to rank local order alternatives.
This diagnostic was designed after opening the results. It changes no score.
"""

import json
import sys
from pathlib import Path

import numpy as np

from fingertip.policy import neighbors, refine
from sweep.weak import Windowed
from swivel.audit import model

from .score import load


def diagnose(root):
    d = max(load(), key=lambda a: a["attempts"][-1]["effort"])
    fit = model(d)
    ix = d["ports"]
    with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
        q, u = p["approach_q"][:, ix], p["approach_u"][:, ix]
        z = np.vstack((p["reach_q"][::40, ix], q[::40]))
        xyz = np.vstack((p["reach_xyz"], p["xyz"]))
    rows = []
    for order in neighbors(fit):
        body, err, _ = refine(fit, z, xyz, order)
        law = Windowed(body, q, u)
        rows.append(
            {
                "order": [ix[i] for i in order],
                "xyz_rms": float(err),
                "effort_rms": float(law.rms),
            }
        )
    return {"seed": d["seed"], "alternatives": rows}


if __name__ == "__main__":
    print(json.dumps(diagnose(Path(sys.argv[1])), indent=2, allow_nan=False))
