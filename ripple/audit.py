"""Audit the discovery and decisions from measurement packets, with no physics engine."""

import json
import sys
from pathlib import Path

import numpy as np

from bough.cut import cut, infer
from glide.dynamics import regressor
from sweep.weak import difference
from tray.policy import locate, path

from .learn import Stream
from .margin import obstruction
from .metric import graph, links, metric
from .score import load


def audit(folder):
    masks = 0
    margins = []
    records = 0
    for d in load():
        with np.load(folder / f"{d['seed']}.npz", allow_pickle=False) as data:
            q, u, p = [data["reach_" + k] for k in ("q", "u", "xyz")]
            h = Stream(q, u, p)
            np.testing.assert_array_equal(h.vis, d["ports"])
            report = h.check()
            np.testing.assert_array_equal(report["order"], d["reach"][-1]["order"])
            np.testing.assert_array_equal(report["depths"], d["reach"][-1]["depths"])
            assert report["switch"] == d["reach"][-1]["switch"]
            records += 1
            if "q" not in data:
                assert d["failure"]
                continue
            _, m, e = h.parts
            np.testing.assert_array_equal(data["q"][0], q[-1])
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
            np.testing.assert_allclose(body.gains, d["gain_fit"])
            np.testing.assert_allclose(law.theta, d["parameters"], atol=1.0e-7)
            off = np.setdiff1d(np.arange(d["n"]), h.order)
            views = np.array(
                [
                    links(m[s], e[s])
                    for s in [slice(None), slice(0, None, 2), slice(1, None, 2)]
                ]
            )
            scores = obstruction(views, h.order, d["k"])
            np.testing.assert_array_equal(off[scores <= 1.0], d["active"])
            margins.append(
                {
                    "seed": d["seed"],
                    "risk": scores.tolist(),
                    "radius": float(min(abs(1 - scores))),
                }
            )
            for key in ("plain", "slow"):
                np.testing.assert_array_equal(
                    data[key + "_targets"], data["reach_targets"]
                )
                _, _, depth, ev, _ = graph(
                    *metric(data[key + "_q"], data[key + "_u"]), h.order
                )
                np.testing.assert_array_equal(depth.max(0), d[key]["depth"])
                np.testing.assert_allclose(ev, d[key]["evidence"])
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
    return {"reaches": records, "masks": masks, "margins": margins}


if __name__ == "__main__":
    print(json.dumps(audit(Path(sys.argv[1])), indent=2))
