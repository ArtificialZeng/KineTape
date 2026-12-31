"""Three partial views. No link has a common triangle in any two views."""

from itertools import combinations, product

import numpy as np

from stranger.sense import Frame, Limits, detect, norm


def covers(sets, n, limit):
    by_node = [[] for _ in range(n)]
    for i, row in enumerate(sets):
        for v in row:
            by_node[v].append(i)
    answers = []

    def search(remaining, solution):
        if len(answers) >= limit:
            return
        if not remaining:
            answers.append(solution)
            return
        choices = None
        for node in sorted(remaining, key=lambda u: len(by_node[u])):
            valid = [i for i in by_node[node] if remaining.issuperset(sets[i])]
            if not valid:
                return
            if choices is None or len(valid) < len(choices):
                choices = valid
                if len(valid) == 1:
                    break
        for i in choices:
            search(remaining.difference(sets[i]), [*solution, i])

    search(set(range(n)), [])
    return answers


def unique_cover(sets, n, message):
    answers = covers(sets, n, 2)
    if len(answers) != 1:
        raise ValueError(message)
    return answers[0]


def bars(clouds, n, rho, joint=False):
    """Each observed point belongs to exactly one pairwise overlap."""
    k = 4 * n
    if any(len(c) != k for c in clouds):
        raise ValueError("visibility")
    a, b = np.triu_indices(k, 1)
    lengths = [norm(c[a] - c[b]) for c in clouds]
    rows = []
    which = []
    pairs = list(combinations(range(3), 2))
    for h, (i, j) in enumerate(pairs):
        idx = np.argsort(lengths[j])
        sorted_lengths = lengths[j][idx]
        tolerance = 4 * rho + 1e-11
        left = np.searchsorted(sorted_lengths, lengths[i] - tolerance)
        right = np.searchsorted(sorted_lengths, lengths[i] + tolerance, side="right")
        for l in np.flatnonzero(right > left):
            for r in idx[left[l] : right[l]]:
                rows.append((i * k + a[l], i * k + b[l], j * k + a[r], j * k + b[r]))
                which.append(h)
    if joint:
        # Retain the union of the small complete partitions. Assembly will
        # cover the original observations, so no premature choice is needed.
        possible = covers(rows, 3 * k, 33)
        if not possible or len(possible) > 32:
            raise ValueError("bar search budget")
        solutions = sorted({i for sol in possible for i in sol})
    else:
        solutions = unique_cover(rows, 3 * k, "ambiguous bar partition")
    groups = [[] for _ in pairs]
    for s in solutions:
        groups[which[s]].append(np.array(rows[s]).reshape(2, 2) % k)
    if joint:
        if any(len(g) > 2 * n or not g for g in groups):
            raise ValueError("bar candidate budget")
        return [np.asarray(g) for g in groups]
    if not all(len(g) == n for g in groups):
        raise ValueError("missing bar")
    return np.array(groups)


def assemble(clouds, n, rho, *, screen=None):
    joint = screen is not None
    matches = bars(clouds, n, rho, joint)
    # A and B occur at home. A and C occur in view 1. B and C occur in view 2.
    # Each later copy is unoriented, so there are eight possible endpoint flips.
    candidates = np.array(
        list(product(*(range(len(g)) for g in matches), range(2), range(2), range(2)))
    )
    i, j, k, fa, fb, fc = candidates.T

    def pair(g, ids, flip):
        z = matches[g][ids]
        return z[:, 0], np.where(flip[:, None] > 0, z[:, 1, ::-1], z[:, 1])

    a, a1 = pair(0, i, fa)
    b, b2 = pair(1, j, fb)
    c1, c2 = pair(2, k, fc)
    indices = [np.c_[a, b], np.c_[a1, c1], np.c_[b2, c2]]
    local = [[0, 1, 2, 3], [0, 1, 4, 5], [2, 3, 4, 5]]
    D = np.zeros((len(candidates), 6, 6))
    for x, ix, positions in zip(clouds, indices, local, strict=True):
        points = x[ix]
        sq = np.sum((points[:, :, None] - points[:, None, :]) ** 2, axis=3)
        D[:, np.array(positions)[:, None], positions] = sq
    center = np.eye(6) - np.ones((6, 6)) / 6
    gram = -0.5 * (center @ D @ center)
    vals = np.linalg.eigvalsh(gram)
    # Necessary distance to the cone of PSD matrices of rank at most three.
    rem = np.sqrt(
        (vals[:, :3] ** 2).sum(1) + (np.minimum(vals[:, 3:], 0.0) ** 2).sum(1)
    )
    maxerr = 4 * rho * (2 * np.sqrt(D) + 4 * rho)
    tol = 0.5 * np.linalg.norm(maxerr, axis=(1, 2)) + 1e-11
    keep = np.flatnonzero(rem <= tol)
    if joint:
        keep = np.array(
            [
                s
                for s in keep
                if all(len(set(ix[s])) == 4 for ix in indices)
                and screen(
                    gram[s],
                    local,
                    [x[ix[s]] for x, ix in zip(clouds, indices, strict=True)],
                    rho,
                )
            ],
            dtype=int,
        )
        rows = [
            tuple(u + 4 * n * t for t, ix in enumerate(indices) for u in ix[s])
            for s in keep
        ]
        solution = keep[unique_cover(rows, 12 * n, "ambiguous joint cover")]
    else:
        rows = [(i[s], n + j[s], 2 * n + k[s]) for s in keep]
        solution = keep[unique_cover(rows, 3 * n, "ambiguous rigid closure")]
    view_ids = [z[solution] for z in indices]
    return gram[solution], view_ids, local, len(keep)


def align(x, y, proper):
    a = x.mean(0)
    b = y.mean(0)
    u, _, vh = np.linalg.svd((y - b).T @ (x - a))
    r = u @ vh
    if proper and np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vh
    return r, b - r @ a


def observe(clouds, coordinates, efforts, target, rho, *, screen=None):
    n = len(coordinates[0])
    G, ids, local, kept = assemble(clouds, n, rho, screen=screen)
    w, V = np.linalg.eigh(G)
    points = V[:, :, 3:] * np.sqrt(np.maximum(0.0, w[:, None, 3:]))
    frames = [
        Frame(q, np.tile(np.eye(3), (n + 1, 1, 1)), np.zeros((n + 1, 3)), u)
        for q, u in zip(coordinates, efforts, strict=True)
    ]
    tip = None
    residual = 0.0
    for i in range(n):
        home = clouds[0][ids[0][i]]
        # Fix global reflection once. The two other rotations must be proper.
        rr, tt = align(points[i, local[0]], home, False)
        p = points[i] @ rr.T + tt
        ref = home.mean(0)
        if target in ids[0][i]:
            tip = i + 1
            ref = clouds[0][target]
        frames[0].p[i + 1] = ref
        for s in [1, 2]:
            x = p[local[s]]
            y = clouds[s][ids[s][i]]
            r, t = align(x, y, True)
            residual = max(residual, float(norm(x @ r.T + t - y).max()))
            frames[s].R[i + 1] = r
            frames[s].p[i + 1] = r @ ref + t
    if tip is None:
        raise ValueError("missing target")
    # Empirical consistency gate for estimated poses. The rigorous distance
    # test above does not itself bound orientation fit under ill-conditioning.
    for level in (
        [0.0] if rho == 0 else [2e-5, 5e-5, 0.0001, 0.0002, 0.0005, 0.001, 0.002, 0.004]
    ):
        lim = Limits(rho=level * 0.15, alpha=level)
        body, _ = detect(frames[0], frames[1:], lim)
        if body is not None:
            return body, ids, tip, kept, residual, level
    raise ValueError("pose to motor match failed")
