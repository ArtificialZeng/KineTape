"""Fit the tool's path in the inferred tree. No geometry for hidden limbs."""

from itertools import islice

import numpy as np
from scipy.spatial.transform import Rotation

from fingertip.identify import fit
from fingertip.policy import refine
from reach.flow import Sensitivity
from sweep.weak import Windowed

from .stroke import ancestry, extensions, path_ports, tree


def arc(s, xyz):
    # Local oriented circle fit using a nominal gain for the initializer only.
    x = s * 0.9
    A = np.stack([np.ones(len(x)), np.sin(x), 1 - np.cos(x)], axis=1)
    p, u, v = np.linalg.lstsq(A, xyz, rcond=None)[0]
    w = np.cross(u, v)
    w /= np.linalg.norm(w)
    return 0.9 * w, p + np.cross(w, u)


def seed_fit(rows, vis, order):
    n = len(vis)
    w = []
    c = []
    poses = []
    frames = []
    q = np.zeros(n)
    for k in vis:
        s, p, _ = rows[k]
        j = vis.index(k)
        for a, y in zip(s, p, strict=True):
            q[j] = a
            poses.append(q.copy())
            frames.append(y)
    for i in order:
        k = vis[i]
        spin, offset = arc(*rows[k][:2])
        # Undo previously moved ancestors in the p = R1 R2 ... Rn convention.
        for j, a, b in zip(order, w, c, strict=False):
            if vis[j] < k:
                rot = Rotation.from_rotvec(-q[j] * a)
                spin = rot.apply(spin)
                offset = b + rot.apply(offset - b)
        w.append(spin)
        c.append(offset)
    z, p = np.array(poses), np.array(frames)
    return fit(z, p, order, np.array(w), np.array(c), p[0])[0], z, p


class Identity:
    def __init__(self, rows):
        self.D, self.S, self.var = ancestry(rows)
        self.vis = path_ports(rows)
        # Measured strength for the coupling-magnitude baseline.
        amp = np.max(np.abs(np.array([r[2] for r in rows])), axis=1)
        self.strength = np.linalg.norm(np.maximum(amp, amp.T)[:, self.vis], axis=1)
        sub = self.D[np.ix_(self.vis, self.vis)]
        paths = list(islice(extensions(sub), 13))
        if not paths or len(paths) > 12:
            raise ValueError("path orientation unresolved")
        self.guesses = []
        for order in paths:
            model, self.z, self.p = seed_fit(rows, self.vis, order)
            self.guesses.append(model)

    def update(self, q, u, xyz, goal, drop):
        z = np.vstack([self.z, q[::40]])
        p = np.vstack([self.p, xyz])
        proposals = sorted(
            [refine(b, z, p, b.motors) for b in self.guesses], key=lambda e: e[1]
        )
        self.guesses = [b for b, _, _ in proposals]
        b, rms, _ = proposals[0]
        law = Windowed(b, q, u)
        geom = Sensitivity(b, z, goal, drop)
        margin = proposals[1][1] if len(proposals) > 1 else None
        ready = bool(
            rms <= 60e-6
            and (margin is None or margin > 69e-6)
            and min(b.gains) > 0.55
            and max(b.gains) < 1.4
            and geom.risk <= 0.00038
            and law.rms <= 0.12
        )
        order = np.array(self.vis)[b.motors]
        return (
            b,
            law,
            geom,
            {
                "ready": ready,
                "xyz": rms,
                "second": margin,
                "risk": geom.risk,
                "effort": law.rms,
                "order": order,
                "parents": tree(self.D, self.S, self.vis, b.motors),
            },
        )
