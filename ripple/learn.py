"""Switch from all motors to the inferred task motors using measured packets."""

import numpy as np

from bough.infer import Identity
from bough.stroke import tree
from fingertip.identify import discover
from reach.flow import repair

from .metric import graph, metric


def visible(q, p):
    n = q.shape[1]
    i, j = np.triu_indices(n)
    x = q - q.mean(0)
    design = np.column_stack([np.ones(len(q)), x, x[:, i] * x[:, j]])
    if len(q) <= design.shape[1]:
        raise ValueError("short visual history")
    inv = np.linalg.pinv(design)
    beta = inv @ p
    rms = np.linalg.norm(p - design @ beta) / np.sqrt(len(q) - len(beta))
    return np.linalg.norm(beta[1 : n + 1], axis=1) / np.maximum(
        1.0e-12, rms * np.linalg.norm(inv[1 : n + 1], axis=1)
    )


class Stream(Identity):
    def __init__(self, q, u, xyz):
        self.p = xyz
        self.signal = visible(q[::40], xyz)
        self.vis = np.flatnonzero(self.signal > 5.5)
        if not 2 <= len(self.vis) <= 9:
            raise ValueError("unresolved or excessive visible support")
        self.z = q[::40, self.vis]
        options = {tuple(b.motors): (b, r) for b, r, _, _ in discover(self.z, xyz)}
        for _ in range(2):
            best, rms = min(options.values(), key=lambda x: x[1])
            if rms <= 60.0e-6:
                break
            for other, r, _ in repair(best, self.z, xyz):
                key = tuple(other.motors)
                if key not in options or options[key][1] > r:
                    options[key] = (other, r)
        fits = sorted(options.values(), key=lambda x: x[1])[:4]
        self.guesses = [b for b, _ in fits]
        self.rms = fits[0][1]
        self.parts = metric(q, u)
        self.strength = np.linalg.norm(
            np.mean(abs(self.parts[1]), axis=0)[:, self.vis], axis=1
        )
        self.connect(self.guesses[0])

    def connect(self, b):
        self.order = self.vis[b.motors]
        self.D, self.S, self.versions, self.evidence, self.grad = graph(
            *self.parts, self.order
        )

    def update(self, *args):
        b, law, sense, d = super().update(*args)
        self.connect(b)
        d["parents"] = tree(self.D, self.S, self.vis, b.motors)
        return b, law, sense, d

    def check(self):
        return {
            "order": self.order,
            "xyz": self.rms,
            "depths": self.versions,
            "switch": bool(
                self.rms <= 60.0e-6 and np.all(self.versions == self.versions[0])
            ),
        }
