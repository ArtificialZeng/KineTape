"""Unknown hinge trees with one trackable point per link and fresh clutter."""

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

from glide.audit import reference
from glide.drive import DT, LIMIT, acceptable, excursion, steer
from nameless.models import SOURCES
from stranger.sim import unit
from sweep.run import PositionRig
from sweep.weak import propose

from .adjust import adjust
from .identify import discover


class Scene(PositionRig):
    def __init__(self, root, i, seed, noise):
        super().__init__(root, i, seed, noise)
        self.photo = np.random.default_rng(seed * 41)
        self.markers = np.arange(self.n) * 6 + self.photo.integers(0, 6, self.n)
        self.markers[-1] = self.target

    def frame(self, rho):
        x = self.raw()[self.markers]
        x += rho * unit(self.photo, self.n) * self.photo.random((self.n, 1))
        spurious = self.photo.uniform(
            x.min(0) - 0.10,
            x.max(0) + 0.10,
            (int(self.photo.integers(1, self.n + 1)), 3),
        )
        ix = self.photo.permutation(len(x) + len(spurious))
        return (self.positions[-1], np.vstack([x, spurious])[ix]), ix


def wave_for(n, rng):
    wave = excursion(rng, n)
    sign = rng.choice([-1.0, 1.0], n)
    offset = rng.permutation(np.linspace(-0.145, 0.145, n))

    def wave2(t):
        p, v = wave(t)
        angle = (t - 0.24) * np.pi / 0.38
        return (
            sign * (0.445 * np.cos(angle) + offset) + 0.38 * p,
            -sign * 0.445 * np.pi / 0.38 * np.sin(angle) + 0.38 * v,
        )

    return wave2


def check(b, body, ids, truth):
    matches = np.array([p[k] for p, k in zip(truth, ids, strict=True)])
    consistent = np.all(matches == matches[:1]) and np.array_equal(
        np.sort(matches[0]), np.arange(b.n)
    )
    mapping = np.r_[-1, matches[0]]
    tree = {(mapping[i], mapping[j], m) for i, j, m, _ in body.labels}
    actual = {(b.parent[j], j, b.port[j]) for j in range(b.n)}
    return bool(consistent), bool(tree == actual)


def trial(root, i, seed, rho=5e-6, noise=1e-6):
    b = Scene(root, i, seed, noise)
    wave = wave_for(b.n, np.random.default_rng(231 * seed))
    row = {
        "seed": seed,
        "model": list(SOURCES)[i],
        "rho": rho,
        "n": b.n,
        "passed": False,
        "stop": "refused",
        "attempts": [],
        "start": b.start,
    }
    photos = []
    keys = []
    seq = [0, 1, 4, 2, 3] if rho else [0, 1, 2]
    tipid = ids = None
    body = None
    try:
        for delay in [0, 0.24, 0.12, 0.12, 0.14] if rho else [0, 0.24, 0.38]:
            if delay:
                b.motion(wave, delay)
            p, k = b.frame(rho)
            photos.append(p)
            keys.append(k)
        tipid = int(np.flatnonzero(keys[0] == b.n - 1)[0])
        for attempt in range(3):
            note = {}
            row["attempts"].append(note)
            fresh = False
            if attempt:
                b.motion(wave, 0.38)
                if rho:
                    fresh = True
                    p, k = b.frame(rho)
                    photos.append(p)
                    keys.append(k)
                    seq.append(len(photos) - 1)
            q, u = np.asarray(b.positions), np.asarray(b.efforts)
            note.update(ticks=b.ticks, views=len(photos))
            try:
                coords, clouds = zip(*(photos[j] for j in seq), strict=True)
                if body is not None and fresh:
                    predicted = body.forward(coords[-1])[0][1:]
                    _, hits = linear_sum_assignment(cdist(predicted, clouds[-1]))
                    extra = np.vstack([ids, hits])
                    candidate, fit = adjust(body, extra, clouds, np.array(coords))
                    note["fit"] = fit
                    if fit > 5 * rho + 1e-8:
                        body = None
                        raise ValueError("inconsistent continuation")
                    body = candidate
                    ids = extra
                elif body is None:
                    candidate, ids, tip, cost, fit = discover(
                        clouds, np.asarray(coords), tipid, rho
                    )
                    note.update(stage=cost, fit=fit)
                    if fit > 5 * rho + 1e-8:
                        raise ValueError("poor point fit")
                    body = candidate
                ok, graph = check(b, body, ids, [keys[j] for j in seq])
                row.update(
                    points=ok,
                    graph=graph,
                    ids=ids,
                    tree=body.labels,
                    gain_error=float(np.max(abs(body.gains - abs(b.gain)))),
                    tip=tip,
                )
                est, path, end, diag = propose(body, tip, b.goal, q, u)
                note.update(diag)
                if not acceptable(note):
                    if "steer" not in row and diag["ik"] <= 0.0003:
                        row["steer"] = b.ticks * DT
                        wave = steer(wave, end, b.ticks * DT)
                    note["why"] = "insufficient"
                    continue
                forces, diag = est.check_path(*path)
                note.update(diag)
                if (
                    not acceptable(note)
                    or not np.isfinite(forces).all()
                    or np.max(abs(forces)) > LIMIT
                ):
                    note["why"] = "limit"
                    continue
            except ValueError as e:
                note["why"] = str(e)
                continue
            note["why"] = "commit"
            row.update(remaining=b.error(), commit=b.ticks * DT)
            arrival, hold, drift = b.run(forces, path)
            maximum = float(abs(reference(b, path) - forces).max())
            row.update(
                stop="open-loop",
                arrival=arrival,
                hold=hold,
                drift=drift,
                maximum=maximum,
                passed=bool(ok and graph and hold <= 0.002 and maximum <= 0.055),
            )
            break
    except (ValueError, RuntimeError) as e:
        row["stop"] = str(e)
    row.update(seconds=b.ticks * DT, work=b.work, trace=b.trace)
    seq = [k for k in seq if k < len(photos)]
    packet = {
        "q": np.array(b.positions),
        "efforts": np.array(b.efforts),
        "target": tipid,
        "goal": b.goal,
        "views": np.array([photos[j][0] for j in seq]),
        **{f"cloud{k}": photos[j][1] for k, j in enumerate(seq)},
    }
    return row, packet
