"""Change support only when the task demands a more precise model."""

import numpy as np

from catfall.motion import HZ
from keystone.policy import run
from overlap.policy import wave
from prism.model import family
from spindle.policy import Wait, ancestry
from wake.drive import delays, fields
from wake.policy import infer

from .fit import fit, locate
from .world import Body


def reach(f, q):
    # The second pad's address is hidden. Both endpoints cover the affine family.
    paths = ancestry(f.model.body.parent)
    edges = (2 * f.path.astype(float) - 1) * f.w
    return float(
        max(np.max(abs(paths @ (edges * (1 + f.d * x) * q))) for x in (f.low, f.high))
    )


def act(n, goal, turn, read, move, grip, log, freeze):
    hist = infer(n, read, move, log)
    f = family(hist, [])
    risk = f.error(goal)
    log["risk"] = risk

    def advance(u):
        x = move(u)
        hist.obs = np.vstack([hist.obs, x])
        hist.cmds = np.vstack([hist.cmds, u])

    def follow(u):
        hist.moves.append(u)
        return move(u)

    if risk < 0.0005:
        k, h = f.select(0.5 * (f.low + f.high))
        log["choice"] = "stay"
        physical = k.body.physical(k.law.cargo, h), k.body.delta * (1 + h)

        def revise(history, blocks):
            g = family(history, blocks)
            return g.select(0.5 * (g.low + g.high))
    else:
        log["choice"] = "transfer"
        for _ in range(50):
            gap = reach(f, hist.obs[-1, 1:])
            if gap < 0.0075:
                break
            advance(np.zeros((8, n)))
        else:
            raise Wait("approach")
        grip()
        t = len(hist.obs) - 1
        log.update(transfer=t, reach=gap, checks=[])
        prev = None
        for duration in (1, 1.5, 2, 3):
            advance(wave(n, 0.023, duration))
            site, theta, ratio = locate(hist, f, t)
            row = {"site": site, "theta": theta, "ratio": ratio, "tick": len(hist.obs)}
            log["checks"].append(row)
            if site == -1:
                prev = None
                if ratio < 0.12:
                    raise Wait("same grip")
                continue
            if prev is None or prev[0] != site:
                prev = (site, theta)
                continue
            delta = abs(theta - prev[1])
            prev = (site, theta)
            row["delta"] = delta
            if ratio < 0.45 and delta < 0.004:
                break
        else:
            raise Wait("uncertain")
        k, h, par, physical = fit(hist, f, t, site, theta)
        log["other"] = site

        def revise(history, blocks):
            nonlocal par
            model, mass, par, _ = fit(hist, f, t, site, theta, blocks, par)
            return model, mass

    hist.model, hist.ratio = k, h
    log.update(h=h, commit=len(hist.obs))
    (v, m), p = physical
    law = k.law
    L = law.lin * law.inertia - law.added * law.cargo
    Z = law.z * law.inertia - law.added * np.outer(law.cargo.conj(), law.cargo)
    delay, drive = delays(fields(hist.obs[: 4 * HZ], hist.cmds[: 4 * HZ]), L, Z, 4 * HZ)
    x = abs(k.body.delta) ** 2 * (1 + h) / law.added
    log.update(
        home=[p.real, p.imag],
        x=x,
        spin=law.inertia - 1 - law.added,
        drive=drive.tolist(),
        lags=delay.tolist(),
        linear=np.column_stack([L.real, L.imag]).tolist(),
    )
    log["stroke"] = np.column_stack((v.real, v.imag)).tolist()
    log["mass"] = m.tolist()
    freeze(Body.read(log))
    return run(hist, goal, turn, follow, "chord", log, revise=revise)
