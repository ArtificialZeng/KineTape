"""Replay the high-level controller from the fitted carrier and noisy packets."""

import sys
from pathlib import Path

import numpy as np

from compass.policy import bands
from glide.dynamics import regressor
from stranger.sense import Body, Frame, Limits
from sweep.weak import Windowed, difference
from tray.policy import locate

from .design import BUDGET, common, decision, next_motion, posterior
from .motion import rotate
from .score import load


def model(d):
    m = d["ports"]
    n = len(m)
    frame = Frame(
        np.zeros(n),
        np.tile(np.eye(3), (n + 1, 1, 1)),
        np.vstack([np.zeros((n, 3)), d["home"]]),
        None,
    )
    return Body(
        frame,
        [
            (
                i,
                i + 1,
                m.index(k),
                "R",
                np.asarray(d["w"][i]),
                np.asarray(d["v"][i]),
                0.0,
                0.0,
            )
            for i, k in enumerate(d["order"])
        ],
        Limits(),
    )


def audit(root):
    count = reads = branches = 0
    for d in load():
        if "readings" not in d:
            continue
        with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
            body = model(d)
            ix, off = d["ports"], d["off"]
            law = Windowed(body, p["approach_q"][:, ix], p["approach_u"][:, ix])
            Y = regressor(body, *difference(p["tare_q"]))
            w = np.sin(np.pi * (np.arange(len(Y)) + 0.5) / len(Y)) ** 4
            tare = (w / w.sum()) @ (p["tare_u"][1:] - Y @ law.theta)
            np.testing.assert_allclose(tare, d["tare"], atol=1.0e-8)
            first = locate(body, body.n, law.theta, p["loaded_q"], p["loaded_u"] - tare)
            np.testing.assert_allclose(first.mass, d["estimate"])

            def observe(key, entry, law=law, first=first, p=p, ix=ix, tare=tare):
                H, b, eps, *_ = bands(
                    law, first, p[key + "_q"][:, ix], p[key + "_u"][:, ix] - tare
                )
                r = np.linalg.lstsq(H / eps[:, None], b / eps, rcond=None)[0]
                y = rotate(first.local, r)
                np.testing.assert_allclose(y, entry["turn"], atol=1.0e-8)
                return y

            n, turn = len(off), d["turn"]
            x = np.full(n, common(turn))
            init = d["readings"][0]
            np.testing.assert_allclose(init["cmd"], x)
            shared = (x, observe("first", init))
            reads += 1
            count += 1
            for name, b in d["branches"].items():
                hist = [shared]
                branches += 1
                try:
                    target = next_motion(n, turn, hist, name)
                    for k, entry in enumerate(b["readings"], 2):
                        np.testing.assert_allclose(target, entry["cmd"], atol=1.0e-8)
                        hist.append((target, observe(name + str(k), entry)))
                        reads += 1
                        np.testing.assert_allclose(
                            posterior(n, hist), entry["fits"], atol=1.0e-8
                        )
                        target, i, g, r = decision(n, turn, hist)
                        if k == 2:
                            assert bool(r > BUDGET) == b["extra"]
                    if not b["readings"]:
                        assert "failure" in b
                        continue
                    np.testing.assert_allclose(
                        [off[i], g, r],
                        [b["drive"], b["gain"], b["radius"]],
                        atol=1.0e-8,
                    )
                    assert (r <= BUDGET) == ("yaw_error" in b)
                except ValueError as exc:
                    assert b["failure"] == str(exc)
                    continue
                if "effort" in b:
                    u = np.vstack([p["common_u"][:, off], p[name + "_ring_u"]])
                    np.testing.assert_allclose(0.0005 * np.sum(u**2), b["effort"])
    return count, reads, branches


if __name__ == "__main__":
    print(
        audit(Path(sys.argv[1])), "loaded prefixes, angle estimates and continuations"
    )
