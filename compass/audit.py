"""Reconstruct the measured decisions, without stepping MuJoCo."""

import sys
from pathlib import Path

import numpy as np

from stranger.sense import Body, Frame, Limits
from sweep.weak import Windowed
from tray.moving import WINDOW
from tray.policy import locate

from .disk import vertices
from .policy import CLOCK, read
from .score import CASES, load


def reconstruct(d):
    n = len(d["order"])
    frame = Frame(
        np.zeros(n),
        np.tile(np.eye(3), (n + 1, 1, 1)),
        np.vstack([np.zeros((n, 3)), d["home"]]),
        None,
    )
    edges = [
        (i, i + 1, k, "R", np.asarray(a), np.asarray(v), 0.0, 0.0)
        for i, (k, a, v) in enumerate(zip(d["order"], d["w"], d["v"], strict=True))
    ]
    return Body(frame, edges, Limits(rho=0.0, alpha=0.0))


def check_support(w):
    # A covering circle is minimal iff its center belongs to the convex hull
    # of its contacts. Test the maximum angular gap independently.
    pts = vertices(w["A"], w["b"], w["eps"])
    if not len(pts):
        assert w["center"] is None
        return
    delta = pts - w["center"]
    length = np.linalg.norm(delta, axis=1)
    r = w["radius"]
    assert abs(length.max() - r) < 1.0e-9
    if r > 1.0e-9:
        ring = delta[length > r - 1.0e-9]
        angles = np.sort(np.arctan2(ring[:, 1], ring[:, 0]))
        assert np.diff(np.r_[angles, angles[0] + 2 * np.pi]).max() <= np.pi + 1.0e-5


def audit(folder):
    count = 0
    for r in load():
        d = r["run"]
        with np.load(folder / f"{r['seed']}-direct.npz", allow_pickle=False) as packet:
            body = reconstruct(d)
            assert (d["order"] == r["truth"]) == d["graph"]
            fit = Windowed(body, packet["q"], packet["u"])
            first = locate(
                body, body.n, fit.theta, packet["loaded_q"], packet["loaded_u"]
            )
            np.testing.assert_allclose(first.mass, d["estimate"], atol=1e-8)
            if "failure" in d:
                continue
            hit = round(2000 * r["impact"])
            for kind in ["q", "u"]:
                a = packet["push_" + kind]
                b = packet["bias_" + kind]
                np.testing.assert_array_equal(a[:hit], b[:hit])
                assert not np.array_equal(a[hit + 1 :], b[hit + 1 :])
            for c in CASES:
                q, u = packet[c + "_q"], packet[c + "_u"]
                assert len(q) == len(u) + 1 == 3021
                prev = None
                commitment = None
                for clock, w in zip(CLOCK, d[c]["windows"], strict=True):
                    assert clock == w["clock"]
                    t = 2 * clock
                    obs = read(
                        fit,
                        first,
                        q[t - WINDOW : t + 1],
                        u[t - WINDOW : t],
                        prev,
                        clock == CLOCK[-1],
                    )
                    for k, v in obs.items():
                        if isinstance(v, str) or v is None:
                            assert w[k] == v
                        else:
                            np.testing.assert_allclose(v, w[k], atol=2e-8)
                    if commitment is None and obs["status"] == "correct":
                        commitment = clock
                    check_support(w)
                    prev = obs
                    count += 1
                rule = d[c]["rules"]["strict"]
                assert rule["clock"] == (commitment or CLOCK[-1])
                assert (rule["mode"] == "disk") == (commitment is not None)
    return count


if __name__ == "__main__":
    print(audit(Path(sys.argv[1])), "windows reconstructed")
