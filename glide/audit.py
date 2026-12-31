"""Detached inverse-dynamics scorer, called only after completing a launch."""

import mujoco as mj
import numpy as np


def independent(gains, rows, path):
    """Per-port inertia, viscosity, spring, bias and two gravity terms."""

    def design(q, v, a):
        return np.stack(
            [a, v, q, np.ones_like(q), np.cos(q * gains), np.sin(q * gains)], axis=-1
        )

    q, v, a, y = map(np.asarray, zip(*rows, strict=True))
    X = design(q, v, a)
    coeff = np.array(
        [
            np.linalg.lstsq(x, b, rcond=1e-9)[0]
            for x, b in zip(X.transpose(1, 0, 2), y.T, strict=True)
        ]
    )
    return (design(*path) * coeff).sum(-1)


def coupled(rows, path):
    """Fit all ports jointly with a regularized affine state-space model."""
    q, v, a, y = map(np.asarray, zip(*rows, strict=True))
    X = np.hstack([q, v, a])
    mu = X.mean(axis=0)
    sd = np.maximum(X.std(axis=0), 1e-7)
    A = (X - mu) / sd
    coeff = np.linalg.solve(
        A.T @ A + 0.01 * len(A) * np.eye(A.shape[1]), A.T @ (y - y.mean(axis=0))
    )
    return (np.hstack(path) - mu) / sd @ coeff + y.mean(axis=0)


def audit(rig, body, rows, path, forces):
    baseline = independent(body.gains, rows, path)
    affine = coupled(rows, path)
    truth = reference(rig, path)
    return metrics(truth, forces, affine, baseline)


def reference(rig, path):
    d = mj.MjData(rig.m)
    truth = []
    for q, v, a in zip(*path, strict=True):
        d.qpos[:] = rig.home
        d.qpos[rig.order] += rig.gain * q
        d.qvel[rig.order] = rig.gain * v
        d.qacc[rig.order] = rig.gain * a
        mj.mj_inverse(rig.m, d)
        if d.nefc:
            raise ValueError("nominal joint limit")
        truth.append(d.qfrc_inverse[rig.order] * rig.gain)
    return np.array(truth)


def metrics(truth, forces, affine, baseline):
    diff = np.abs(truth - forces)
    return {
        "max_error": float(diff.max()),
        "rms_error": float(np.mean(diff**2) ** 0.5),
        "coupled_rms": float(np.mean((truth - affine) ** 2) ** 0.5),
        "coupled_max": float(np.max(abs(truth - affine))),
        "independent_max": float(np.max(abs(truth - baseline))),
        "independent_rms": float(np.mean((truth - baseline) ** 2) ** 0.5),
        "effort_samples": np.stack([forces[::20], truth[::20], baseline[::20]]),
    }
