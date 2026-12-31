"""Reconstruct loaded decisions from the carrier fit and measured motor packets."""

import sys
from pathlib import Path

import numpy as np

from glide.dynamics import regressor
from sweep.weak import Windowed, difference
from swivel.audit import model
from tray.policy import locate

from .design import decide, forced, tilt
from .motion import WIDTH, feasible, measure
from .score import load


def same(x, y):
    np.testing.assert_allclose(x, y, atol=1.0e-8, rtol=1.0e-8)


def identify(d, p):
    body = model(d)
    ix = d["ports"]
    law = Windowed(body, p["approach_q"][:, ix], p["approach_u"][:, ix])
    Y = regressor(body, *difference(p["tare_q"]))
    w = np.sin(np.pi * (np.arange(len(Y)) + 0.5) / len(Y)) ** 4
    tare = (w / w.sum()) @ (p["tare_u"][1:] - Y @ law.theta)
    same(tare, d["tare"])
    first = locate(body, body.n, law.theta, p["loaded_q"], p["loaded_u"] - tare)
    same(first.mass, d["estimate"])
    same(first.local, d["local"])
    return body, first


def audit(root):
    bodies = reads = commands = 0
    for d in load():
        with np.load(root / f"{d['seed']}.npz", allow_pickle=False) as p:
            if "off" not in d:
                assert "failure" in d and not d["branches"]
                continue
            body, first = identify(d, p)
            bodies += 1
            ix, off, turn = d["ports"], d["off"], d["turn"]
            for name, b in d["branches"].items():
                if "reuse" in b:
                    assert len(d["branches"]["aligned"]["reads"]) <= 1
                    continue
                base = p["base_q"], p["base_u"]
                up = tilt(first, turn, name != "fixed")
                key = "aligned" if name == "early" else name
                if "trace" in b:
                    q = p[name + "_run_q"]
                    u = p[name + "_run_u"]
                    assert q.shape == (7601, d["n"]) and u.shape == (7600, d["n"])
                    same(q[0], base[0][-1])
                    same(q[::40, off] - q[0, off], np.array(b["trace"])[:, 8:])
                for i, t in enumerate(b["reads"], 1):
                    end = 1800 if i == 1 else 3680
                    goal = np.array(d["goal"])
                    goal = goal + (0.30 if i == 1 else 0.54) * (d["destination"] - goal)
                    up = feasible(body, base[0][-1, ix], goal, up, i == 1)
                    same(up, t["up"])
                    now = p[key + str(i) + "_q"], p[key + str(i) + "_u"]
                    if "trace" in b:
                        same(q[end + 1 - WIDTH : end + 1], now[0])
                        same(u[end - WIDTH : end], now[1])
                        same(np.max(abs(q[: end + 1, off] - q[0, off])), t["drift"])
                    scale, y = measure(body, first, ix, off, base, now)
                    same(scale, t["scale"])
                    same(y, t["y"])
                    result = decide(scale, y, turn)
                    assert result.get("reason") == t.get("reason")
                    for k in result.keys() - {"reason"}:
                        same(result[k], t[k])
                    if name == "early":
                        assert "reason" in result and i == 1
                        try:
                            result = forced(scale, y, turn)
                        except ValueError as exc:
                            assert str(exc) == b["failure"]
                            break
                    else:
                        reads += 1
                    if "command" in result:
                        assert i == len(b["reads"])
                        same(result["gain"], b["gain"])
                        same(result["command"], b["command"])
                        commands += 1
                    elif i == 2:
                        assert b["failure"] == result["reason"]
                    base = now
                    up = -0.110 * up / np.linalg.norm(up)
                assert "command" in b or "failure" in b
    return bodies, reads, commands


if __name__ == "__main__":
    print(audit(Path(sys.argv[1])), "loaded prefixes, distinct decisions, commands")
