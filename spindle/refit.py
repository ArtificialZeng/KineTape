"""Exploratory point estimator for noisy records. No confidence guarantee."""

from functools import lru_cache

import numpy as np
from scipy.optimize import least_squares

from .policy import LIMIT, LOOKS, Body, Wait, ancestry, fit
from .signal import COUNT, design, finish, stroke


def guess(free, full):
    l, z, el, ez = free
    h = z.diagonal().real
    if np.min(h) <= 0:
        raise Wait("diagonal")
    a = full[0] - l
    on = abs(a) > el + full[2]
    if not on.any():
        raise Wait("payload")
    score = abs(a) ** 2 / h
    r = int(np.argmin(np.where(on, score, np.inf)))
    tip = int(np.argmax(np.where(on, score, 0)))
    link = (abs(z.real) > ez) | (abs(z.imag) > ez)
    m = abs(z[r]) ** 2 / h
    up = link & (m[None, :] > m[:, None])
    p = np.where(up.any(1), np.argmin(np.where(up, m, np.inf), axis=1), -1)
    paths = ancestry(p)
    if not paths[:, r].all() or tip in p or not np.array_equal(paths[tip], on):
        raise Wait("tree")
    # Start with a common load scale from all path ports.
    k = np.median(abs(a[on]) ** 2 / (full[1].diagonal().real - h)[on])
    axes = (a[r] / k) * (h / z[r].conj())
    mass = np.linalg.solve(paths.T, m / abs(axes[r]) ** 2)
    return p, tip, axes, mass, k


@lru_cache(maxsize=8)
def whiten(n, count):
    """Compress the samples and eliminate offset, drag, inertias and free L."""
    x = design(stroke(n, False))
    y = design(stroke(n, True)[:count])
    j = 3 + 2 * n
    nuisance = np.vstack((x[:, :j], y[:, :j]))
    nuisance = np.column_stack((nuisance, np.r_[np.zeros(len(x)), y[:, 2]]))
    # Free quadratic, load change linear, load change quadratic.
    a = np.column_stack(
        (
            nuisance,
            np.vstack((x[:, j:], y[:, j:])),
            np.vstack((np.zeros_like(x[:, 3:]), y[:, 3:])),
        )
    )
    q, r = np.linalg.qr(a)
    return q[:, j + 1 :].T, r[j + 1 :, j + 1 :]


def project(n, y, sigma):
    count = len(y) - (COUNT + 1)
    free = fit(y[: COUNT + 1], n, sigma, False)
    full = fit(y[COUNT + 1 :], n, sigma, True)
    parent, tip, axes, mass, k = guess(free, full)
    if k <= 0:
        raise Wait("scale")
    paths = ancestry(parent)
    on = paths[tip]
    q, r = whiten(n, count)
    b = q @ y
    i, j = np.triu_indices(n)
    off = i != j
    # Contributions of individual link masses to each quadratic coefficient.
    pairs = (paths[:, i] & paths[:, j]).astype(float)
    load = pairs[tip]
    eye = np.eye(n)
    du = np.column_stack((eye, 1j * eye))

    def values(x):
        u = x[:n] + 1j * x[n : 2 * n]
        z = u[i].conj() * u[j]
        total = x[2 * n : -1] @ pairs
        extra = x[-1] * load
        return u, z, total, extra

    def objective(x):
        u, z, total, extra = values(x)
        a = x[-1] * u * on
        f, g = z * total, z * extra
        return r @ np.r_[f.real, f.imag[off], a.real, a.imag, g.real, g.imag[off]] - b

    def jacobian(x):
        u, z, total, extra = values(x)
        dz = du[i].conj() * u[j, None] + u[i, None].conj() * du[j]
        free = np.column_stack(
            (dz * total[:, None], z[:, None] * pairs.T, np.zeros(len(z)))
        )
        a = np.column_stack((x[-1] * on[:, None] * du, np.zeros((n, n)), u * on))
        g = np.column_stack((dz * extra[:, None], np.zeros((len(z), n)), z * load))
        return r @ np.vstack(
            (free.real, free.imag[off], a.real, a.imag, g.real, g.imag[off])
        )

    x0 = np.r_[axes.real, axes.imag, np.maximum(mass, 1.0e-8), k]
    res = least_squares(
        objective,
        x0,
        jac=jacobian,
        x_scale="jac",
        bounds=(np.r_[np.full(2 * n, -np.inf), np.zeros(n + 1)], np.inf),
        max_nfev=40,
    )
    if not res.success or res.x[-1] <= 0 or np.linalg.matrix_rank(res.jac) < len(x0):
        raise Wait("fit")
    if np.linalg.norm(res.fun) > sigma * (np.sqrt(len(b) - len(x0)) + 4):
        raise Wait("residual")
    u, _, _, _ = values(res.x)
    body = Body(parent, tip, res.x[2 * n : -1] / res.x[-1], 1.0, 0.0, u, np.zeros(n))
    return body, sigma * np.linalg.pinv(res.jac)[: 2 * n]


def risk(body, cov_factor, q, goal):
    """Local 3-sigma diagnostic conditional on the estimated graph."""
    paths = ancestry(body.parent)
    values = []
    for i in sorted(set(range(len(q))) - set(body.parent)):
        v = paths[i] * q
        err = abs(v @ body.axes - (goal if i == body.tip else -goal))
        a, b = np.split(cov_factor, 2)
        scale = np.linalg.norm([v @ a, v @ b], ord=2)
        values.append(err + 3 * scale)
    return max(values)


def cautious(body, factor, goal):
    """Minimize total linearized endpoint variance among exact solutions."""
    path = ancestry(body.parent)
    leaves = sorted(set(range(len(path))) - set(body.parent))
    paths = path[leaves].astype(float)
    a, b = np.split(factor, 2)
    gram = (a @ a.T + b @ b.T) * (paths.T @ paths)
    whitening = np.linalg.cholesky(gram + np.eye(len(path)) * np.trace(gram) * 1.0e-10)
    u = paths * body.axes
    task = np.where(np.array(leaves) == body.tip, goal, -goal)
    design = np.linalg.solve(whitening, np.vstack((u.real, u.imag)).T).T
    z = np.linalg.lstsq(design, np.r_[task.real, task.imag], rcond=1.0e-10)[0]
    return np.linalg.solve(whitening.T, z)


def plan(n, y, sigma, goal):
    try:
        body, factor = project(n, y, sigma)
    except Wait as exc:
        return str(exc), None, {}
    proposals = {"plain": body.plan(goal)[0], "variance": cautious(body, factor, goal)}
    options = {
        name: (q, risk(body, factor, q, goal))
        for name, q in proposals.items()
        if max(abs(q)) <= 1
    }
    if not options:
        return "range", body, options
    best = min(options, key=lambda k: options[k][1])
    return (best if options[best][1] <= LIMIT else "width"), body, options


def perform_refit(n, goal, sigma, sense):
    sweep = stroke(n, True)
    count = LOOKS[-1]
    y = np.r_[sense(stroke(n, False)), sense(sweep[:count])]
    state, body, options = plan(n, y, sigma, goal)
    end = options[state][0] if state in options else np.zeros(n)
    sense(finish(sweep, count - 1, end)[1:])
    return state, body, options
