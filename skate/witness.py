"""New single-normal intervention on the 48 physical pairs from Pivot."""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from pivot.geometry import motion
from pivot.plant import Sibling
from pivot.twins import family
from weave.identify import matvec, record, sweep

from .identify import axis, velocity
from .plant import Plane


def specimen(seed):
    n = 4 + seed % 5
    basis = Rotation.random(
        random_state=np.random.default_rng(seed + 68123)
    ).as_matrix()
    (frac, axes, _), a, b = family(seed, n, 1.24)
    traces = []
    metrics = []
    for member, body in enumerate((a, b)):
        r = Sibling(seed, n, 1.24, member, noise=0.0, encoder_sd=0.0)
        r.frame_axes = basis
        r.normal = basis[2]
        r.play(np.zeros((1, n)))
        raw = Plane.guide(r, sweep(71, n, size=550, amplitude=0.05))
        q, R, _d = record(raw, r.bias)
        traces.append(np.column_stack([q, R.reshape(len(q), 9)]))
        M, _, arms, cm, E, _ = body
        below = np.r_[np.cumsum(frac[:0:-1])[::-1], 0.0]
        ell = frac[:, None] * cm + below[:, None] * arms
        c = ell.sum(0)
        tail = np.cumsum(ell[:0:-1], axis=0)[::-1]
        path = []
        j = r.holder
        while j != -1:
            path.insert(0, int(j))
            j = r.parent[j]
        h = np.zeros_like(r.axes)
        h[path] = np.cross(axes[1:], tail)
        model = r.parent, c, h, r.axes
        p, norm, correction, _ = axis(model, raw, r.bias)
        Q = motion(model, q, R)[0][:, [-1, *path]]
        pos = matvec(Q, cm) + np.cumsum(matvec(Q, arms), axis=1) - matvec(Q, arms)
        center = matvec(Q, ell).sum(1)
        x = pos - center[:, None, :]
        orbital = (frac[None, :, None] * np.cross(x[2:-2], velocity(x))).sum(1)
        B = Q[2:-2]
        skew = B.swapaxes(-1, -2) @ velocity(Q)
        omega = skew[:, :, [2, 0, 1], [1, 2, 0]]
        I = E.trace(axis1=1, axis2=2)[:, None, None] * np.eye(3) - E
        spin = matvec(B @ I, omega).sum(1) / M
        exact = orbital + spin
        change = exact - exact[0]
        residual = change - (correction - correction[0])
        metrics.append(
            {
                "moment": np.max(np.linalg.norm(change, axis=1)),
                "relative_error": np.linalg.norm(residual) / np.linalg.norm(change),
                "normal_sine": np.linalg.norm(np.cross(norm, r.normal)),
                "point_error": np.linalg.norm(p - r.point),
            }
        )
    return {
        "seed": seed,
        "max_gap": np.max(abs(traces[0] - traces[1])),
        "members": metrics,
    }


if __name__ == "__main__":
    cases = [specimen(s) for s in range(2351000, 2351048)]
    Path("skate/witness.json").write_text(
        json.dumps(cases, allow_nan=False, indent=2) + "\n"
    )
