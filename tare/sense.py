"""Look for persistent changes in motor dynamics, insensitive to a constant effort jump."""

import numpy as np

from plumb.infer import code
from plumb.policy import modulate


def features(log):
    q, v, u = log[:-1].transpose(1, 0, 2)
    a = np.diff(log[:, 1], axis=0) * 1000.0
    n = q.shape[1]
    i, j = np.triu_indices(n)
    x = np.column_stack(
        [
            np.ones(len(q)),
            q,
            v,
            a,
            (a[:, :, None] * q[:, None, :]).reshape(len(q), -1),
            v[:, i] * v[:, j],
        ]
    )
    return x, u


class Watch:
    def __init__(self, baseline):
        X, y = features(baseline)
        Q, R = np.linalg.qr(X, mode="reduced")
        self.coeff = np.linalg.solve(R, Q.T @ y)
        E = y - X @ self.coeff
        self.eps = max(
            0.018, 1.8 * np.percentile(np.linalg.norm(np.diff(E, axis=0), axis=1), 99)
        )

    def onset(self, log, point):
        # After persistent dynamic evidence, backtrack to the first abrupt
        # departure in the short buffer. A single jump never triggers action.
        left = max(0, point - 225)
        X, y = features(log[left : point + 2])
        norm = np.linalg.norm(np.diff(y - X @ self.coeff, axis=0), axis=1)
        hits = np.flatnonzero(norm > 2 * self.eps)
        return min(point, left + int(hits[0]) + 1) if len(hits) else point

    def detect(self, window):
        X, y = features(window)
        error = y - X @ self.coeff
        norm = np.linalg.norm(np.diff(error, axis=0), axis=1)
        hits = norm > self.eps
        indices = np.where((np.convolve(hits, np.ones(12), "valid") >= 7) & hits[:-11])[
            0
        ]
        return (int(indices[0]) + 1 if len(indices) else None), float(np.max(norm))


def wave(n, T=1770):
    return modulate(code(n, T, 0.003), 0.014)


def search(n, observe):
    ref = np.tile(wave(n), (2, 1))
    count = 1760
    logs = [observe(ref[:count])]
    detector = Watch(logs[0])
    notes = []
    end = count
    for idx in range(count, 5280, 55):
        end = idx + 55
        logs.append(observe(ref[idx:end]))
        merged = np.concatenate(logs[-2:])[-88:]
        onset, signal = detector.detect(merged)
        notes.append([end, signal / detector.eps])
        if onset is not None:
            point = end - len(merged) + onset
            log = np.concatenate(logs)
            return log, detector.onset(log, point), notes
    return np.concatenate(logs), None, notes
