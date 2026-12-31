"""Register unordered, partially occluded points without initial rigid labels."""

from itertools import combinations

import numpy as np
from scipy.spatial.distance import cdist

from stranger.sense import Frame, Limits, norm


def components(n, groups):
    owner = np.arange(n)
    for group in groups:
        for v in group[1:]:
            owner[owner == owner[v]] = owner[group[0]]
    return [np.flatnonzero(owner == k).tolist() for k in np.unique(owner)]


def match(home, seen, n, rho):
    """Find the unique home index supported by any rigid four-point match."""
    anchors = cdist(home, home)
    ranges = cdist(seen, seen)
    k = len(seen)
    edges = {}
    neighbors = [set() for _ in seen]
    for a, b in combinations(range(k), 2):
        left, right = np.where(abs(anchors - ranges[a, b]) <= 4 * rho + 1e-11)
        for i, j in zip(left, right, strict=True):
            if i == j:
                continue
            edges.setdefault((a, b, i), set()).add(j)
            edges.setdefault((b, a, j), set()).add(i)
            neighbors[a].add((b, i, j))
    choices = [set() for _ in seen]
    quads = set()
    for a in range(k):
        for b, i, j in neighbors[a]:
            for c in range(b + 1, k):
                pool = edges.get((a, c, i), set()) & edges.get((b, c, j), set())
                for l in pool - {i, j}:
                    for d in range(c + 1, k):
                        remaining = (
                            edges.get((a, d, i), set())
                            & edges.get((b, d, j), set())
                            & edges.get((c, d, l), set())
                        ) - {i, j, l}
                        for m in remaining:
                            nodes = (a, b, c, d)
                            quads.add(nodes)
                            for u, v in zip(nodes, (i, j, l, m), strict=True):
                                choices[u].add(int(v))
    if any(len(s) != 1 for s in choices):
        raise ValueError("ambiguous point identity")
    ids = np.array([next(iter(s)) for s in choices])
    if len(set(ids)) != k:
        raise ValueError("home index collision")
    groups = components(k, sorted(quads))
    if len(groups) < n and k == 4 * n:
        # Additional accidental near-rigid edges cannot justify merging bodies.
        # A valid frame must admit a partition, not merely overlapping cliques.
        solutions = []

        def cover(remaining, selected):
            if len(solutions) > 1:
                return
            if not remaining:
                solutions.append(selected)
                return
            node = min(remaining)
            for row in sorted(quads):
                if node in row and remaining.issuperset(row):
                    cover(remaining.difference(row), selected + [list(row)])

        cover(set(range(k)), [])
        if len(solutions) == 1:
            groups = solutions[0]
    if len(groups) != n or min(map(len, groups)) < 4:
        raise ValueError("ambiguous observed groups")
    return ids, groups


def register(home, clouds, coordinates, efforts, targets, rho):
    n = len(coordinates[0])
    matched = [match(home, c, n, rho) for c in clouds]
    groups = components(
        len(home), [ids[g].tolist() for ids, parts in matched for g in parts]
    )
    if len(groups) != n:
        raise ValueError("incomplete overlap")
    owner = np.zeros(len(home), int)
    for i, g in enumerate(groups, 1):
        owner[g] = i
    selected = owner[targets]
    if len(set(selected)) != len(selected):
        raise ValueError("multiple goals on one link")
    centers = np.vstack([np.zeros(3), [home[g].mean(0) for g in groups]])
    centers[selected] = home[targets]
    first = Frame(np.zeros(n), np.tile(np.eye(3), (n + 1, 1, 1)), centers, None)
    angle = 0.0
    position = rho
    frames = []
    for (ids, parts), c, q, f in zip(
        matched, clouds, coordinates, efforts, strict=True
    ):
        p = np.zeros_like(centers)
        R = first.R.copy()
        for part in parts:
            g = owner[ids[part[0]]]
            x = home[ids[part]]
            y = c[part]
            a = x.mean(0)
            b = y.mean(0)
            u, _, vh = np.linalg.svd((y - b).T @ (x - a))
            R[g] = u @ np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vh))]) @ vh
            distance = norm(centers[g] - a)
            p[g] = b + R[g] @ (centers[g] - a)
            sv = np.linalg.svd(x - a, compute_uv=False)
            chord = 4 * np.sqrt(len(x)) * rho / max(1e-14, norm(sv[1:])) + 1e-12
            if chord >= 0.04:
                raise ValueError("insufficient point spread")
            angle = max(angle, 2 * np.arcsin(chord / 2))
            position = max(position, 3 * rho + distance * chord)
        frames.append(Frame(q, R, p, f))
    return (
        first,
        frames,
        selected,
        groups,
        [x[0] for x in matched],
        Limits(rho=position, alpha=angle),
    )
