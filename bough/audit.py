"""Reconstruct inference and corrections from saved observations, without MuJoCo."""

import sys
from pathlib import Path

import numpy as np

from glide.dynamics import regressor
from sweep.weak import difference
from tray.policy import locate, path

from .cut import cut, infer
from .infer import Identity
from .score import load
from .stroke import strokes


def audit(folder):
    masks = 0
    switches = 0
    for d in load():
        with np.load(folder / f"{d['seed']}.npz", allow_pickle=False) as data:
            samples = iter(data["drive"])
            n = d["n"]

            def take(q, v, a, t, stream=samples, n=n):
                raw = next(stream)
                np.testing.assert_allclose(
                    raw[: 1 + n * 3], np.r_[t, q, v, a], atol=1e-9
                )
                return raw[1 + 3 * n : -3], raw[-3:]

            rows, rest, t = strokes(n, d["goal"], take)
            assert next(samples, None) is None
            switches += 4 * n
            h = Identity(rows)
            assert h.vis == d["ports"]
            np.testing.assert_array_equal(h.D, d["direct"])
            np.testing.assert_array_equal(h.S, d["seen"])
            np.testing.assert_allclose(data["q"][0], rest)
            assert abs(t - d["seconds"]) < 1e-7
            z = data["q"][:, h.vis]
            f = data["u"][:, h.vis]
            xyz = data["xyz"]
            for k, diag in enumerate(d["attempts"]):
                end = 160 * (12, 20, 32)[k]
                body, law, _, report = h.update(
                    z[: end + 1],
                    f[:end],
                    xyz[: end // 40 + 1],
                    d["goal"],
                    d["destination"],
                )
                assert diag["ready"] == report["ready"]
                for key in ["parents", "order"]:
                    np.testing.assert_array_equal(report[key], diag[key])
            Y = regressor(body, *difference(data["tare_q"]))
            w = np.sin(np.pi * (np.arange(len(Y)) + 0.5) / len(Y)) ** 4
            tare = (w / w.sum()) @ (data["tare_u"][1:] - Y @ law.theta)
            np.testing.assert_allclose(tare, d["tare"], atol=1.0e-8)
            first = locate(
                body, body.n, law.theta, data["loaded_q"], data["loaded_u"] - tare
            )
            assert abs(first.mass - d["estimate"]) < 1e-7
            plan = path(
                body,
                body.n,
                law.theta,
                data["loaded_q"][-1],
                np.asarray(d["destination"]),
                1.84,
                first,
            )
            off, depth, active, k, use, sigma = cut(body, first.mass, plan, h.vis, h.S)
            for val, key in [
                (off, "off"),
                (depth, "depth"),
                (active, "active"),
                (use, "use"),
                (sigma, "sigma"),
            ]:
                np.testing.assert_allclose(val, d[key], atol=1.0e-7)
            assert k == d["k"]
            for name, b in d["branches"].items():
                if name != b["packet"]:
                    assert b == d["branches"][b["packet"]]
                    continue
                q = data[name + "_q"][:, h.vis]
                u = data[name + "_u"][:, h.vis]
                result = infer(law, first, q, u - tare, use)
                for key in ["H", "y", "x", "trim", "eps"]:
                    np.testing.assert_allclose(result[key], b[key], atol=2.0e-7)
                masks += 1
    return switches, masks


if __name__ == "__main__":
    print(
        audit(Path(sys.argv[1])), "switches and distinct branch decisions reconstructed"
    )
