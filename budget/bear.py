"""Identification from simultaneous rest acceleration queries at known mounts."""

import numpy as np


def residuals(mounts, efforts):
    B = np.vstack(mounts)
    if np.linalg.matrix_rank(B) != len(B):
        raise ValueError("cannot separate mount wrenches")
    return np.linalg.lstsq(B.T, efforts, rcond=None)[0].reshape(-1, 6)


def observe(mounts, empty_mass, hold_delta, up, ask, count=2):
    """At rest only. B and force coordinates are in each local marker frame.

    ask() supplies an excess effort p and its joint acceleration response.
    up[i] is the gravity-compensating acceleration at mount i. The empty
    mass matrix and empty holding effort are assumed known.
    """
    if count not in (1, 2, 3):
        raise ValueError("use one to three queries")
    static = residuals(mounts, hold_delta)
    columns = []
    for _ in range(count):
        p, a = ask()
        wrenches = residuals(mounts, p - empty_mass @ a)
        columns.append((np.asarray(mounts) @ a, wrenches))
    out = []
    for i, g in enumerate(up):
        F, T = np.split(static[i], 2)
        m = F @ g / (g @ g)
        h = np.cross(g, T) / (g @ g)
        W, Jw = [], []
        for motion, load in columns:
            v, w = np.split(motion[i], 2)
            f, torque = np.split(load[i], 2)
            if not W:
                d = np.cross(w, g)
                if np.linalg.norm(d) <= 1e-10:
                    raise ValueError("first angular response parallel to gravity")
                h += g * (d @ (f - m * v - np.cross(w, h)) / (d @ d))
            W.append(w)
            Jw.append(torque - np.cross(h, v))
        W, Jw = np.array(W).T, np.array(Jw).T
        if np.linalg.matrix_rank(W) != count:
            raise ValueError("dependent angular responses")
        out.append((m, h, W, Jw))
    return out
