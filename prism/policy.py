"""Infer a task's missing precision and synthesize one quantized measurement."""

import numpy as np

from keystone.policy import run

from .model import family
from .motion import excite
from .probe import alphabet, midpoint, plan, thresholds


def budget(f, goal, tolerance):
    return alphabet(abs(f.gain(f.low)), abs(f.gain(f.high)), abs(goal), tolerance)


def deliver(hist, initial, goal, turn, move, transmit, log):
    f = initial
    bits = (budget(f, goal, 0.0005) - 1).bit_length()
    log.update(bits=bits, ideal=budget(f, goal, 0.001), risk=f.error(goal))
    code = 0
    if bits:
        _, i, _ = plan(hist.root.parent, hist.obs[hist.contact[0] + 10 :], f)
        u = excite(f, goal, i)
        x = move(u)
        hist.obs = np.vstack((hist.obs, x))
        hist.cmds = np.vstack((hist.cmds, u))
        f = family(hist, [])
        gain, i, w = plan(hist.root.parent, x, f)
        cuts = thresholds(f, i, bits)
        code = transmit(w, cuts)
        log.update(edge=i, gain=float(gain), code=code)
    k, h = midpoint(f, bits, code)
    hist.model, hist.ratio = k, h
    log.update(commit=len(hist.obs), h=float(h))

    def follow(u):
        hist.moves.append(u)
        return move(u)

    def revise(history, blocks):
        return midpoint(family(history, blocks), bits, code)

    return run(hist, goal, turn, follow, "chord", log, revise=revise)
