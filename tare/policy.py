"""A causal policy with no simulator imports and no pickup argument."""

import numpy as np

from plumb.policy import smooth

from .coeff import fit
from .goal import command, envelope
from .recover import recover
from .sense import search, wave


def inspect(A, data, start, dq, height, tracking=False):
    try:
        B = fit(data, width=1.65)
        f, parent, r = recover(A, B, tracking=tracking)
        q = command(f, start, dq, height)
        rho, pos, angle, ex, v = r.evaluate(q, start, dq, height)
        clearance, bound = envelope(f, q, start, dq, height, rho * 2.4)
        ev = np.linalg.eigvalsh(f.I)
        spin = np.linalg.norm(f.W, axis=1)
        stats = {
            "tilt_bound_deg": float(np.rad2deg(bound)),
            "scale_std": float(rho / np.sqrt(f.mass)),
            "position_std_mm": float(pos * 1000),
            "angle_std_deg": float(np.rad2deg(angle)),
            "clearance": float(clearance),
            "linear_mm": float(1000 * np.linalg.norm(ex[:3])),
            "linear_deg": float(np.rad2deg(np.linalg.norm(ex[3:]))),
            "cost": float(r.sol.cost),
            "gravity_condition": float(f.ratio),
        }
        if (
            f.linear < 3
            or ev[0] < 1.0e-5
            or ev[-1] > 1.18 * sum(ev[:2])
            or np.max(spin) > 1.8
            or f.mass < 0.05
            or f.mass > 12
        ):
            reason = "physics"
        elif np.linalg.norm(ex[:3]) > 0.0003 or np.linalg.norm(ex[3:]) > 0.003:
            reason = "reach"
        elif clearance < 0:
            reason = "scale"
        elif bound > np.deg2rad(0.5):
            reason = "tilt"
        elif np.linalg.norm(ex[:3]) + 2.6 * pos > 0.001:
            reason = "position"
        elif np.linalg.norm(ex[3:]) + 2.6 * angle > np.deg2rad(0.5):
            reason = "angle"
        else:
            reason = "accept"
        return (f, parent, q, v), {"reason": reason, **stats}
    except (ValueError, np.linalg.LinAlgError, FloatingPointError):
        return None, {"reason": "fit"}


def next_move(probe, candidate, start, targeted=True):
    if candidate is None:
        return probe, 0.0
    f, _, q, v = candidate
    a = f.order
    # Design a displacement that most changes the torque along the weakest
    # vertical parameter, preserving height to first order at the reference.
    i, j = np.triu_indices(len(a))
    C = np.zeros((len(a), len(a)))
    C[i, j] = np.cross(f.W[i], f.P[j]) @ v
    C[j, i] = C[i, j]
    g = f.P @ f.up
    P = np.eye(len(g)) - np.outer(g, g) / max(g @ g, 1.0e-12)
    _, s, Vt = np.linalg.svd(C @ P)
    u = Vt[0] if targeted else P @ np.cos(np.arange(len(g)) + 1.0)
    u = u / np.linalg.norm(u)
    t = np.arange(len(probe)) / len(probe)
    ref = probe.copy()
    d = q[a] - start[a]
    drift = d * min(0.14, 0.014 / max(np.linalg.norm(d), 1.0e-12))
    ref[:, a] += np.outer(smooth(4 * t), drift)
    ref[:, a] += 0.014 * np.outer(np.sin(2 * np.pi * t) * np.sin(np.pi * t) ** 2, u)
    return ref, float(np.linalg.norm(C @ u) / max(s[0], 1.0e-12))


def decide(n, height, observe, targeted=True):
    log, t, signals = search(n, observe)
    if t is None:
        return log, t, signals, None, [], []
    first, second = np.split(wave(n), 2)
    start = log[t, 0]
    # Enter the loaded sweep from the observed pose without a state reset.
    transition = (1.0 - smooth(np.arange(90) / 89))[:, None] * log[-1, 0]
    bridge = observe(transition)
    records = [observe(first)]
    steps = []
    for stage in range(2):
        A = fit(log[: min(t, len(first) * (stage + 1))])
        c, note = inspect(A, np.concatenate(records), start, log[t, 1], height)
        steps.append((c, note))
        if note["reason"] == "accept" or stage == 1:
            break
        ref, ratio = next_move(second, c, start, targeted)
        note["excitation_ratio"] = ratio
        records.append(observe(ref))
    return log, t, signals, bridge, records, steps


def execute(n, observe, initial, goal):
    logs = []
    correction = np.zeros(n)
    for i in range(0, 1500, 10):
        x = smooth(np.arange(i, i + 10) / 900.0)
        target = initial + np.outer(x, goal - initial)
        y = observe(target + correction)
        if i >= 900:
            correction += 0.16 * (goal - y[:, 0].mean(axis=0))
        logs.append(y)
    return np.concatenate(logs)
