"""Constructive algebraic example. An ideal common carrier and independent wrists."""

import json
from math import degrees, radians
from pathlib import Path

import numpy as np

from turn.control import basis, complete, log, rot

from .bear import observe
from .geometry import decide, trajectory


def skew(x):
    return np.cross(x, np.eye(3)).T


def spatial(m, h, J):
    return np.block([[m * np.eye(3), -skew(h)], [skew(h), J]])


def example(k):
    # The extra joint turns a common carrier about z. Each wrist adds free
    # translation and rotation relative to the carrier. All axes align at home.
    size = 6 * k + 1
    rng = np.random.default_rng(7170 + k)
    B, objects = [], []
    g = np.array([0.0, 0.0, 9.81])
    M0 = np.diag(np.linspace(1, 2, size))
    M = M0.copy()
    hold = np.zeros(size)
    for i in range(k):
        b = np.eye(size)[1 + 6 * i : 7 + 6 * i]
        b[:, 0] = [0, 0.2 * (i + 1), 0, 0, 0, 1]
        m = 1 + 0.2 * i
        c = rng.uniform(-0.1, 0.1, 3)
        S = m * (np.outer(c, c) + np.diag(rng.uniform(0.01, 0.026, 3)))
        P = spatial(m, m * c, np.trace(S) * np.eye(3) - S)
        M += b.T @ P @ b
        hold += b.T @ (P @ np.r_[g, np.zeros(3)])
        B.append(b)
        objects.append(P)
    data = []

    def ask():
        p = rng.normal(size=size)
        a = np.linalg.solve(M, p)
        data.append((p, a))
        return p, a

    learned = observe(B, M0, hold, [g] * k, ask)
    different = M0.copy()
    maxima = {}

    def check(key, x):
        maxima[key] = max(maxima.get(key, 0.0), float(np.max(np.abs(x))))

    axes = []
    for (m, h, W, Jw), b, P in zip(learned, B, objects, strict=True):
        check("mass_and_first_moment", spatial(m, h, P[3:, 3:]) - P)
        check("measured_action", P[3:, 3:] @ W - Jw)
        Q = basis(*W.T)
        n = Q[:, 2]
        # complete() imposes the moment cone about its input origin. Recenter
        # first so that positive mass and offset are respected.
        centering = ((h @ h) * np.eye(3) - np.outer(h, h)) / m
        Jc, limits = complete(W, Jw - centering @ W, Q)
        J = Jc + centering
        r = (limits[1] - limits[0]) / 2
        E = 0.85 * r * np.outer(n, n)
        twin = J + E if n @ (P[3:, 3:] - J) @ n < 0 else J - E
        S = np.trace(twin) * np.eye(3) / 2 - twin - np.outer(h, h) / m
        assert np.linalg.eigvalsh(S)[0] > 0
        different += b.T @ spatial(m, h, twin) @ b
        # Hold the carrier and all markers fixed. Each wrist rotates about
        # its own unobserved axis, using the horizontal common path.
        z = decide(radians(30), radians(150), r, 2.0)
        R, w, a = trajectory(z, n, np.linspace(0, 2, 301))
        check("endpoint_rad", log(R[-1].T @ rot(n * z.angle)))
        check(
            "common_moment",
            a @ (P[3:, 3:] - twin) + np.cross(w, w @ (P[3:, 3:] - twin)),
        )
        axes.append(n)
    for p, a in data:
        check("same_query", np.linalg.solve(different, p) - a)
    assert max(maxima.values()) < 1e-9
    new_acceleration = np.linalg.pinv(np.vstack(B)) @ np.ravel(
        [np.r_[np.zeros(3), n] for n in axes]
    )
    change = float(np.linalg.norm((different - M) @ new_acceleration))
    assert change > 1e-4
    return {
        "loads": k,
        "ports": size,
        "queries": len(data),
        "max_abs_residuals": maxima,
        "outside_plane_effort_difference": change,
    }


if __name__ == "__main__":
    rows = []
    for cap in (30, 60, 90, 120, 144, 150, 180):
        z = decide(radians(30), radians(cap), 0.01, 2)
        rows.append(
            {
                "cap_degrees": cap,
                "common_degrees": degrees(z.common_length),
                "axial_degrees": degrees(z.axial_travel),
                "next_read": z.measure_again,
                "peak_moment_floor_Nm": z.peak_moment_floor,
            }
        )
    report = {
        "description": "Algebraic rest queries and analytic trajectory samples. No dynamic rollout.",
        "witnesses": [example(k) for k in [1, 2, 4, 8]],
        "turn_30_degrees_radius_0.01_duration_2": rows,
    }
    Path(__file__).with_name("example.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )
