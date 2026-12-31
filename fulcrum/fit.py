"""Check whether a shorter path explains the only visible trajectory."""

import numpy as np

from fingertip.identify import fit
from fingertip.policy import coordinates
from swivel.fit import Chain, proposal


class Carrier(Chain):
    def __init__(self, q, xyz):
        super().__init__(q, xyz)
        while self.rms < 60.0e-6 and len(self.vis) > 2:
            b = self.guesses[0]
            # Test every one-port deletion in the current order before a full refit.
            c = coordinates(b)[3 + 3 * len(self.vis) :].reshape(-1, 3)
            candidates = []
            for i, j in enumerate(b.motors):
                order = np.delete(b.motors, i)
                order -= order > j
                trial = np.delete(self.vis, j)
                reduced, e, _ = fit(
                    q[:, trial],
                    xyz,
                    order,
                    np.delete(b.w, i, 0),
                    np.delete(c, i, 0),
                    b.start.p[-1],
                )
                if e <= 55.0e-6:
                    candidates.append((e, j, reduced))
            if len(candidates) != 1:
                break
            trial = np.delete(self.vis, candidates[0][1])
            fits = proposal(q[:, trial], xyz)
            error, _, reduced = candidates[0]
            if error < fits[0][1]:
                fits = [(reduced, error)] + [
                    (x, r) for x, r in fits if tuple(x.motors) != tuple(reduced.motors)
                ][:3]
            self.vis = trial
            self.guesses = [x for x, _ in fits]
            self.rms = fits[0][1]
            self.history.append([self.vis, self.rms])
            self.z = q[:, self.vis]
        # Identity.update needs arrays, but the invisible topology stays unknown.
        self.S = np.eye(len(self.S), dtype=bool)
        self.D = np.zeros_like(self.S)

    def update(self, *args):
        body, law, sense, info = super().update(*args)
        info["parents"] = None
        return body, law, sense, info
