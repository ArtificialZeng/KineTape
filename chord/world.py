"""Build a world in a moment basis. No linked physics engine."""

import ctypes
import os
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from pivot.geometry import motion
from weave.identify import matvec

from .metric import tensor


@lru_cache(maxsize=1)
def native():
    src = Path(__file__).with_name("engine.cpp")
    with tempfile.TemporaryDirectory() as temp:
        lib = Path(temp) / "engine.so"
        subprocess.run(
            [
                os.environ.get("CXX", "c++"),
                "-O3",
                "-std=c++17",
                "-shared",
                "-fPIC",
                str(src),
                "-o",
                str(lib),
            ],
            check=True,
        )
        engine = ctypes.CDLL(str(lib)).simulate
    engine.argtypes = (
        [ctypes.c_int] * 3
        + [ctypes.c_double]
        + [np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")] * 4
    )
    engine.restype = ctypes.c_int
    return engine


def build(model, z, drives, load=None):
    P, _, _, w = model
    n = len(P)
    if not 1 <= n <= 16:
        raise ValueError("1 to 16 ports required")
    _, ell, order = motion(model, np.zeros((1, n)), np.eye(3))
    theta = z[-10]
    J = tensor(z[: 6 * (n + 1)].reshape(n + 1, 6) / theta)
    o = z[6 * (n + 1) : -10].reshape(n, 3) / theta
    ports = np.column_stack((order[1:], np.where(P == -1, n, P), o, w, drives[:, :4]))
    data = np.r_[ports.ravel(), np.column_stack((ell, J.reshape(n + 1, 9))).ravel()]
    holder = -1
    if load is not None:
        holder, p, K, C = load
        if (
            not 0 <= holder < n
            or p.shape != (3,)
            or K.shape != (3, 3)
            or C.shape != (3, 3)
        ):
            raise ValueError("Invalid moving load")
        data = np.r_[
            data,
            theta / (1 - theta),
            p,
            (tensor(z[-6:] / theta)).ravel(),
            K.ravel(),
            C.ravel(),
        ]
    return (n, holder, data)


def predict(world, tape, q0=None, omega=None, velocity=None, act=None):
    n, h, data = world
    m = n + (3 if h >= 0 else 0)
    if (
        tape.ndim != 2
        or tape.shape[1] != n
        or data.shape != (24 * n + 12 + (31 if h >= 0 else 0),)
    ):
        raise ValueError("Inconsistent world or tape shape")
    init = np.concatenate(
        [
            np.zeros(d) if v is None else np.asarray(v, dtype=float).reshape(d)
            for v, d in [(q0, m), (omega, 3), (velocity, m), (act, n)]
        ]
    )
    result = np.empty((len(tape), 2 * m + 6))
    code = native()(
        n,
        h,
        len(tape),
        0.002,
        np.ascontiguousarray(data, dtype=float),
        init,
        np.ascontiguousarray(tape, dtype=float),
        result,
    )
    if code:
        raise ValueError(f"Unstable virtual motion at tick {code}")
    turns = Rotation.from_rotvec(result[:, m : m + 3]).as_matrix()
    R = np.empty((len(tape) + 1, 3, 3))
    R[0] = np.eye(3)
    for i, t in enumerate(turns):
        R[i + 1] = R[i] @ t
    return (
        np.vstack([init[:m], result[:, :m]]),
        R,
        np.vstack([init[m : m + 3 + m], result[:, m + 3 :]]),
    )


def centers(model, q, R):
    Q, ell, _ = motion(model, q, R)
    return matvec(Q, ell).sum(1)
