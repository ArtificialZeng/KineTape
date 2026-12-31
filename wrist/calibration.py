"""Exploratory joint fit of optical and inertial measurements, after scoring."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from fingertip.identify import blocks, skew
from fingertip.policy import coordinates
from glide.drive import DT
from glide.dynamics import regressor
from stranger.sense import Body, Frame, Limits
from sweep.weak import Windowed, difference, windows
from swivel.audit import model
from tray.policy import locate

from .design import choose, frame, log, normalized
from .score import load
from .sense import effort, inertia, observe


def angular(w, q, H):
    # left angular perturbations of R(t) with respect to each fitted axis.
    n = len(w)
    a = q[:, :, None] * w
    G = Rotation.from_rotvec(a.reshape(-1, 3)).as_matrix().reshape(len(a), n, 3, 3)
    t = np.linalg.norm(a, axis=-1)[:, :, None, None]
    K = skew(a)
    J = (
        np.eye(3)
        + 0.5 * np.sinc(0.5 * t / np.pi) ** 2 * K
        + (1 - np.sinc(t / np.pi)) / np.maximum(t * t, 1.0e-14) * (K @ K)
    )
    B = np.empty((len(q), 3, n, 3))
    R = np.broadcast_to(np.eye(3), (len(q), 3, 3))
    for i in range(n):
        B[:, :, i, :] = (R @ J[:, i]) * q[:, i, None, None]
        R = R @ G[:, i]
    prev = R[:-1].transpose(0, 2, 1)
    delta = Rotation.from_matrix(prev @ R[1:]).as_rotvec()
    k = skew(delta)
    inv = np.eye(3) - k * 0.5 + (k @ k) / 12
    ddelta = (inv @ prev) @ np.diff(B.reshape(len(q), 3, -1), axis=0)
    return H @ np.diff(delta, axis=0) / DT**2, (
        H @ np.diff(ddelta.reshape(len(delta), -1), axis=0)
    ).reshape(-1, 3, 3 * n) / DT**2


def correct(body, ix, off, p, noise=0.0005):
    m = np.array(ix)[body.motors]
    x0 = coordinates(body)
    n = len(m)
    point_q = np.vstack((p["reach_q"][::40, m], p["approach_q"][::40, m]))
    point_p = np.vstack((p["reach_xyz"], p["xyz"]))
    q, u = p["approach_q"][680:], p["approach_u"][680:]
    z, v, a = difference(q[:, off])
    H = windows(len(z), width=168, stride=60)
    Y = H @ u[1:, off]
    design = [
        H @ np.column_stack([np.ones(len(z)), a[:, k], v[:, k]])
        for k in range(len(off))
    ]

    def fun(x):
        pred, J, g, dg = blocks(x, point_q)
        res = [(pred - point_p).ravel() / 3.0e-5, g / 3.0e-5]
        jac = [J.reshape(-1, len(x)) / 3.0e-5, dg / 3.0e-5]
        U, dU = angular(x[3 : 3 + 3 * n].reshape(n, 3), q[:, m], H)
        for y, Z in zip(Y.T, design, strict=True):
            A = np.column_stack([U, Z])
            L = np.linalg.pinv(A)
            c = L @ y
            r = A @ c - y
            dA = np.einsum("ulk,l->uk", dU, c[:3])
            der = dA - A @ (L @ dA) - L[:3].T @ np.einsum("u,ulk->lk", r, dU)
            G = np.zeros((len(y), len(x)))
            G[:, 3 : 3 + 3 * n] = der
            jac.append(G / noise)
            res.append(r / noise)
        fun.J = np.vstack(jac)
        return np.concatenate(res)

    # Project out per-port inertia, armature, damping and bias at each iteration.
    sol = least_squares(fun, x0, jac=lambda x: fun.J, method="lm", max_nfev=8)
    x = sol.x
    w, c = x[3:].reshape(2, n, 3)
    frame = Frame(
        np.zeros(n),
        np.tile(np.eye(3), (n + 1, 1, 1)),
        np.vstack([np.zeros((n, 3)), x[:3]]),
        None,
    )
    return Body(
        frame,
        [
            (i, i + 1, k, "R", w[i], -np.cross(w[i], c[i]), 0.0, 0.0)
            for i, k in enumerate(body.motors)
        ],
        Limits(),
    )


def revise(d, p):
    ix, off = d["ports"], d["off"]
    body = correct(model(d), ix, off, p)
    law = Windowed(body, p["approach_q"][680:, ix], p["approach_u"][680:, ix])
    G = regressor(body, *difference(p["tare_q"]))
    w = np.sin(np.pi * (np.arange(len(G)) + 0.5) / len(G)) ** 4
    tare = (w / w.sum()) @ (p["tare_u"][1:] - G @ law.theta)
    first = locate(body, body.n, law.theta, p["loaded_q"], p["loaded_u"] - tare)
    c = inertia(body, p["approach_q"], p["approach_u"], ix, off)
    obs = [
        observe(body, effort(p["empty_u"], off), ix, off, p[f"q{j}"], p[f"u{j}"])
        for j in range(len(d["reads"]))
    ]
    revised = choose(c, first, d["turn"], obs)
    return c, revised


def study(root):
    rows = []
    for d in load():
        if not d["reads"]:
            continue
        with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
            c, revision = revise(d, p)
        indices = [d["off"].index(k) for k in d["chain"]]
        true = np.asarray(d["axes"])
        target = Rotation.from_rotvec([0.0, 0.0, d["turn"]]).as_matrix()
        entry = {"seed": d["seed"]}
        for name, r, v in [
            ("original", d["reads"][-1], np.array(d["c"])),
            ("joint", revision, c),
        ]:
            result = frame(true, np.array(r["q"])[indices])[0]
            diff = normalized(v[indices]) - normalized(true)
            entry[name] = {
                "axis_error": float(max(np.linalg.norm(diff, axis=1))),
                "ideal": float(np.linalg.norm(log(result @ target.T))),
                "approved": bool(r["enough"]),
                "order": [d["off"][int(j)] for j in r["order"]] == d["chain"],
            }
        rows.append(entry)
    return rows


if __name__ == "__main__":
    print(json.dumps(study(Path(sys.argv[1])), indent=2, allow_nan=False))
