"""No effort inputs. Recover relative servo stiffness by reciprocal motor inertia."""

import numpy as np

from plumb.policy import smooth

from .audit import scan
from .coeff import fit
from .encoder import innovations, learn
from .policy import inspect, next_move
from .sense import wave


def gains(*matrices):
    n = len(matrices[0])
    i, j = np.triu_indices(n, 1)
    graph = np.eye(n)[i] - np.eye(n)[j]
    lhs = []
    rhs = []
    for matrix in matrices:
        a, b = matrix[i, j], matrix[j, i]
        weight = np.minimum(abs(a), abs(b))
        keep = (a * b > 0) & (weight > 2.0e-4 * np.linalg.norm(matrix, ord=np.inf))
        lhs.append(graph[keep] * weight[keep, None])
        rhs.append(weight[keep] * np.log(abs(b[keep] / a[keep])))
    x = np.linalg.lstsq(np.vstack(lhs), np.concatenate(rhs), rcond=1.0e-6)[0]
    return np.exp(x)


def proxy(qv, ref, k):
    out = np.zeros((len(qv), 3, len(k)))
    out[:, :2] = qv
    out[:-1, 2] = (ref[:-1] - qv[1:, 0]) * k
    return out


def detect(n, read):
    free = np.tile(wave(n), (2, 1))
    initial = read(free[:1760])
    dynamic = learn(initial, free[:1760])
    log = [initial]
    history = []
    signal = innovations(dynamic, initial, free[:1760])
    for i in range(1760, 5280, 55):
        y = read(free[i : i + 55])
        u = np.concatenate([log[-1][-2:], y])
        log.append(y)
        z = innovations(dynamic, u, free[i - 2 : i + 55])[1:]
        signal = np.r_[signal, z]
        history.append([i + 55, float(max(signal[-86:]))])
        alarm, t = scan(signal)
        if alarm is not None:
            return np.concatenate(log), free[: i + 55], t, history
    return np.concatenate(log), free[:5280], None, history


def prepare(a, b, u, v):
    n = a.shape[-1]
    mats = [learn(y, r)[0][2 * n + 1 : 3 * n + 1].T for y, r in [(a, u), (b, v)]]
    return mats


def estimate(a, b, u, v, start, dq, H, matrices, equal=False):
    n = a.shape[-1]
    k = np.ones(n) if equal else gains(*matrices)
    # Fix only a numerical scale, not a physical force unit.
    trace = np.diag(matrices[1] - matrices[0]) @ k
    if trace <= 1.0e-12:
        return None, {"reason": "trace"}, k
    scale = k * (0.5 / trace)
    A = fit(proxy(a, u, scale))
    c, note = inspect(A, proxy(b, v, scale), start, dq, H, tracking=True)
    return c, note, scale


def encounter(n, H, read):
    a, u, t, signals = detect(n, read)
    if t is None:
        return a, u, t, signals, None, [], [], []
    start, dq = a[t]
    first, second = np.split(wave(n), 2)
    bridge = read((1.0 - smooth(np.arange(90) / 89))[:, None] * a[-1, 0])
    logs = [read(first)]
    refs = [first]
    steps = []
    for stage in range(2):
        b, v = np.concatenate(logs), np.concatenate(refs)
        end = min(t, len(b))
        mats = prepare(a[:end], b, u[:end], v)
        c, note, k = estimate(a[:end], b, u[:end], v, start, dq, H, mats)
        steps.append((c, note, k, mats))
        if note["reason"] == "accept" or stage == 1:
            break
        ref, _ = next_move(second, c, start)
        refs.append(ref)
        logs.append(read(ref))
    return a, u, t, signals, bridge, logs, refs, steps
