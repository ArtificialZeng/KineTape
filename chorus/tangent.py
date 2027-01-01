"""Approximate a dense tape derivative from one nonlinear trajectory."""

import ctypes
import os
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np

from drift.control import activation


@lru_cache(maxsize=1)
def native():
    src = Path(__file__).with_name("linear.cpp")
    with tempfile.TemporaryDirectory() as path:
        lib = Path(path) / "lin.so"
        subprocess.run(
            [
                os.environ.get("CXX", "c++"),
                "-O3",
                "-std=c++17",
                "-fPIC",
                "-shared",
                str(src),
                "-o",
                str(lib),
            ],
            check=True,
        )
        f = ctypes.CDLL(str(lib)).linear
    f.argtypes = [ctypes.c_int] * 2 + [
        np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    ] * 3
    f.restype = ctypes.c_int
    return f


def coefficients(world, rows):
    n, h, data = world
    if (
        h != -1
        or rows.ndim != 2
        or rows.shape[1] != 3 * n + 3
        or data.shape != (24 * n + 12,)
    ):
        raise ValueError(
            "Need unloaded virtual body and sampled q, rates and command states"
        )
    out = np.zeros((len(rows), 4, n + 6, n + 6))
    if native()(
        n,
        len(rows),
        np.ascontiguousarray(data, dtype=float),
        np.ascontiguousarray(rows, dtype=float),
        out,
    ):
        raise ValueError("Invalid tangent motion")
    return out.transpose(1, 0, 2, 3)


def filtered(basis, drives, stride):
    n = len(drives)
    # Sensitivity of the exact filter at the middle of each interval.
    refs = basis[:, :, None] * np.ones(n)
    y = np.zeros_like(refs[0])
    decay = np.exp(-0.002 / drives[:, 3])
    mids = []
    for i, u in enumerate(refs):
        if i % stride == stride // 2:
            mids.append(y.copy())
        y = u + (y - u) * decay
    return (
        (np.array(mids)[:, :, None, :] * np.eye(n))
        .transpose(0, 2, 1, 3)
        .reshape(len(mids), n, -1)
    )


def jacobian(world, tape, drives, start, trajectory, delta, indices, stride=10):
    n = len(drives)
    d = n + 6
    q, T, v = trajectory
    mid = np.arange(stride // 2, len(tape), stride)
    act = activation(tape, drives[:, 3], start)
    rows = np.column_stack((q[mid], v[mid], act[mid]))
    M, C, K, P = coefficients(world, rows)
    dt = 0.002 * stride
    half = dt / 2
    # Implicit midpoint in the damped drive equations, one solve per knot.
    A = M + half * C + half**2 * K
    input_map = np.eye(d)[:, 6:] * drives[:, 0]
    W = np.linalg.solve(
        A,
        np.concatenate(
            (
                -K[:, :, 6:],
                -(C + half * K)[:, :, 3:],
                np.broadcast_to(input_map, (len(rows), d, n)),
            ),
            axis=2,
        ),
    )[:, 3:]
    G = np.linalg.solve(
        M[:, :6, :6], -np.concatenate((P[:, :6, 6:], M[:, :6, 6:]), axis=2)
    )[:, 3:]
    J = T[mid] @ G
    rate = np.zeros((n + 3, delta.shape[2]))
    pos = np.zeros_like(rate[3:])
    rot = np.zeros_like(rate[:3])
    output = []
    for i in range(len(rows)):
        inc = half * (
            W[i, :, :n] @ pos
            + W[i, :, n : 2 * n + 3] @ rate
            + W[i, :, 2 * n + 3 :] @ delta[i]
        )
        vhalf = rate[3:] + inc[3:]
        rot += dt * (J[i, :, :n] @ (pos + half * vhalf) + J[i, :, n:] @ vhalf)
        pos += dt * vhalf
        rate += 2 * inc
        if (i + 1) * stride in indices:
            output.append(rot.copy())
    return np.stack(output)
