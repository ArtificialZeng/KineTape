"""Decide whether a handover needs simultaneous support, then move cargo B."""

import numpy as np
from scipy.linalg import null_space

from catfall.motion import HZ, smooth
from keystone.policy import run
from prism.model import family
from wake.policy import infer

from .fit import fit


def wave(n, amplitude, seconds=4):
    rng = np.random.default_rng(76332 + n)
    t = np.arange(seconds * HZ) / HZ
    freq = np.arange(3.0, 11.0, 0.127)
    a, b = rng.normal(size=(2, len(freq), n))
    phase = np.outer(t, 2 * np.pi * freq)
    z = (np.sin(phase) @ a + np.cos(phase) @ b) / np.sqrt(len(freq))
    fade = smooth(t / 0.5) * smooth((seconds - t) / 0.8)
    return np.tanh(z) * fade[:, None] * amplitude


def plane(law):
    # q(s)=u f(s)+v g(s) preserves yaw and position for *every* co-carried
    # mass if B(0) and the cargo slopes annihilate the plane and u.T S v=0.
    b = law.cargo
    S = law.z.imag
    M = np.vstack((b.real, b.imag, law.lin.imag))
    N = null_space(M)
    U = np.linalg.svd(S @ N, full_matrices=False)[2]
    u = N @ U[0]
    V = null_space(np.vstack((M, u, u @ S)))
    v = V @ np.linalg.svd(S @ V, full_matrices=False)[2][0]
    return np.column_stack((u, v))


def measure(law, seconds=6):
    P = plane(law)
    t = np.arange(seconds * HZ) / HZ
    env = smooth(t / 0.9) * smooth((seconds - t) / 0.9)
    arc = np.column_stack((np.sin(2 * np.pi * 0.53 * t), np.cos(2 * np.pi * 0.53 * t)))
    offset = env[:, None] * (arc @ P.T)
    amp = 0.53 / np.max(abs(offset))
    cmd = amp * (offset + np.gradient(offset, 1 / HZ, axis=0) * law.lag)
    return np.clip(cmd + wave(len(P), 0.030, seconds), -1, 1)


def prepare(n, read, move, log):
    hist = infer(n, read, move, log)
    f = family(hist, [])
    log["need"] = bool(f.high > f.low)
    return hist, f


def handover(hist, f, move, exchange, log, *, quiet=False):
    n = len(f.w)

    def advance(cmd):
        x = move(cmd)
        hist.cmds = np.vstack((hist.cmds, cmd))
        hist.obs = np.vstack((hist.obs, x))

    def transition(add):
        exchange(add)
        return len(hist.obs) - 1

    rest = np.zeros((4 * HZ, n))
    advance(np.vstack((wave(n, 0.08, 3), rest)))
    excitation = wave(n, 0.030, 6) if quiet else measure(f.model.law)
    if log["need"]:
        grasp = transition(True)
        advance(np.vstack((excitation, rest)))
        release = transition(False)
    else:
        release = transition(False)
        grasp = transition(True)
    advance(excitation)
    log.update(grasp=grasp, release=release, commit=len(hist.obs))
    est = fit(hist, f, grasp, release)
    hist.model, hist.ratio = est.model, est.h
    log.update(
        h=est.h,
        theta_a=est.theta_a,
        retained=est.retained,
        coefficients=[est.a, est.b, est.c],
    )
    log["homes"] = [[float(z.real), float(z.imag)] for z in est.homes]
    return est


def deliver(hist, f, goal, turn, move, log, est):
    grasp, release = log["grasp"], log["release"]

    def follow(u):
        hist.moves.append(u)
        return move(u)

    def revise(h, blocks):
        nonlocal est
        est = fit(h, f, grasp, release, blocks, est.par)
        return est.model, est.h

    return run(hist, goal, turn, follow, "chord", log, revise=revise)
