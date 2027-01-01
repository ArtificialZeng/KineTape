"""Only commanded jets, a scalar meter, its noise specification and a task."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from .signal import design, finish, stroke, unpack

LOOKS = (480, 720, 960, 1200, 1440, 1680)
ALPHA = 0.01
LIMIT = 0.008


class Wait(ValueError):
    """The readings do not yet determine a robust action."""


@lru_cache(maxsize=56)
def decoder(n, loaded, count):
    x = design(stroke(n, loaded)[:count])
    scales = np.linalg.norm(x, axis=0)
    left, s, right = np.linalg.svd(x / scales, full_matrices=False)
    if s[-1] < 1.0e-8:
        raise Wait("rank")
    pinv = ((right.T / s) @ left.T) / scales[:, None]
    return pinv, np.linalg.norm(pinv, axis=1)


def fit(y, n, sigma, loaded):
    inv, length = decoder(n, loaded, len(y))
    k = len(inv) * (1 + len(LOOKS))
    radius = sigma * np.sqrt(2 * np.log(2 * k / ALPHA)) * length + 1.0e-12
    l, z = unpack(inv @ y, n)
    el, ez = unpack(radius, n)
    return l, z, abs(el), abs(ez)


def divide(a, ea, b, eb):
    if np.any(abs(b) <= eb):
        raise Wait("scale")
    val = a / b
    return val, (ea + abs(val) * eb) / (abs(b) - eb)


def ancestry(parent):
    result = np.eye(len(parent), dtype=bool)
    for i, j in enumerate(parent):
        while j != -1:
            if result[i, j]:
                raise Wait("cycle")
            result[i, j] = True
            j = parent[j]
    return result


@dataclass
class Body:
    parent: np.ndarray
    tip: int
    mass: np.ndarray
    scale: complex
    e_scale: float
    ratio: np.ndarray
    e_ratio: np.ndarray

    @property
    def axes(self):
        return self.scale * self.ratio

    def plan(self, goal):
        leaves = sorted(set(range(len(self.parent))) - set(self.parent))
        paths = ancestry(self.parent)[leaves]
        target = np.where(np.array(leaves) == self.tip, goal, -goal)
        a = paths * self.axes
        q = np.linalg.lstsq(
            np.vstack((a.real, a.imag)), np.r_[target.real, target.imag], rcond=1e-10
        )[0]
        common = (paths * self.ratio) @ q
        bound = (
            abs(self.scale * common - target)
            + self.e_scale * abs(common)
            + (abs(self.scale) + self.e_scale) * ((paths * self.e_ratio) @ abs(q))
        )
        return q, float(max(bound))


def infer(free, full):
    l, z, el, ez = free
    ll, zz, ell, ezz = full
    n = len(l)
    h = z.diagonal().real
    eh = ez.diagonal()
    lo, hi = h - eh, h + eh
    if np.any(lo <= 0):
        raise Wait("diagonal")
    # A comparable pair must obey the log-mass triangle inequality through
    # every common comparable witness, including an as-yet unnamed trunk.
    low = np.maximum(0, abs(z) - ez) / np.sqrt(np.outer(hi, hi))
    high = np.minimum(1, (abs(z) + ez) / np.sqrt(np.outer(lo, lo)))
    np.fill_diagonal(low, 1.0)
    related = low > 0
    apart = high < np.max(low[:, None, :] * low[None, :, :], axis=2)
    if np.any(related == apart) or np.any(low > high):
        raise Wait("overlap")
    d = zz.diagonal().real - h
    ed = eh + ezz.diagonal()
    s0 = np.maximum(0, d - ed) / hi
    s1 = (d + ed) / lo
    on = s0 > 0
    off = np.any(apart[:, on], axis=1) | (s1 < np.max(low**2 * s0[None, :], axis=1))
    if not on.any() or np.any(on == off) or np.any(s1 < 0):
        raise Wait("payload")
    r = int(np.argmin(np.where(on, s1, np.inf)))
    if not related[r].all() or np.any(s0[on & (np.arange(n) != r)] <= s1[r]):
        raise Wait("trunk")
    bigger = (low[r, :, None] > high[r, None, :]) & related
    if not np.array_equal(related, bigger | bigger.T | np.eye(n, dtype=bool)):
        raise Wait("order")
    subtree = (abs(z[r]) ** 2 / h) / d[r]
    parent = np.full(n, -1)
    for j in range(n):
        if j != r:
            if not bigger[:, j].any():
                raise Wait("disconnected")
            parent[j] = np.argmin(np.where(bigger[:, j], subtree, np.inf))
    paths = ancestry(parent)
    if not np.array_equal(paths.T, bigger | np.eye(n, dtype=bool)):
        raise Wait("tree")
    tip = int(np.argmin(np.where(on, subtree, np.inf)))
    if tip in parent or not np.array_equal(paths[tip], on):
        raise Wait("dock")
    mass = subtree.copy()
    for i, j in enumerate(parent):
        if j >= 0:
            mass[j] -= subtree[i]
    scale, es = divide(d[r], ed[r], (ll[r] - l[r]).conjugate(), el[r] + ell[r])
    ratio, er = divide(h, eh, z[r].conj(), ez[r])
    ratio[r], er[r] = 1, 0
    return Body(parent, tip, mass, scale, es, ratio, er)


def perform(n, goal, sigma, sense, limit=LIMIT):
    free = fit(sense(stroke(n, False)), n, sigma, False)
    sweep = stroke(n, True)
    seen = np.array([])
    history = []
    for count in LOOKS:
        seen = np.r_[seen, sense(sweep[len(seen) : count])]
        try:
            body = infer(free, fit(seen, n, sigma, True))
            q, bound = body.plan(goal)
            state = "range" if max(abs(q)) > 1 else "width" if bound > limit else "go"
            history.append((count, state, body, q, bound))
            if state == "go":
                break
        except Wait as e:
            history.append((count, str(e), None, None, None))
    final = history[-1]
    end = final[3] if final[1] == "go" else np.zeros(n)
    # Include the last observed sample in the blend, never execute it twice.
    sense(finish(sweep, len(seen) - 1, end)[1:])
    return history
