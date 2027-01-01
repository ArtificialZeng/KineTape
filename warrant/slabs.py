"""One-dimensional projections of a bounded-error regression, with dual witnesses."""

import itertools

import numpy as np


class Unresolved(Exception):
    pass


def restrict(X, y):
    # Approach a feasible point by a sequence of hinge-loss fits. Use only
    # near-active slabs. Dropping constraints can only widen the envelope.
    keep = min(155, len(X))
    p = X.shape[1]
    z = y.copy()
    if keep < len(X):
        for _ in range(16):
            threshold = min(0.999999, np.partition(abs(z), -2 * p)[-2 * p])
            hit = abs(z) > threshold
            loss = z[hit] - threshold * np.sign(z[hit])
            if np.linalg.norm(loss) < 1.0e-6:
                break
            step = np.linalg.lstsq(X[hit], loss, rcond=1.0e-8)[0]
            candidate = z - X @ step
            if np.max(abs(candidate)) > np.max(abs(z)) + 0.2:
                break
            z = candidate
    return np.argpartition(abs(z), -keep)[-keep:]


def enclose(X, y, cap, dirs, archive=None, source=None):
    """Return centers and half widths. To check a witness, skip HiGHS entirely."""
    if not np.isfinite(X).all() or np.linalg.matrix_rank(X) != X.shape[1]:
        raise Unresolved("rank")
    eps = cap + 2.0e-10
    n, d = X.shape
    coefs = np.linalg.lstsq(X, y, rcond=None)[0]
    residual = (y - X @ coefs) / eps
    # For any feasible displacement b from coefs in units of eps,
    # ||b|| <= (||residual||+sqrt(n))/s_min. Twice that is used as a cushion.
    maxnorm = (
        2
        * (np.linalg.norm(residual) + np.sqrt(n))
        / np.linalg.svd(X, compute_uv=False)[-1]
    )
    scale = np.maximum(np.linalg.norm(X, axis=0) / np.sqrt(n), 1.0e-9)
    if source is None:
        import highspy

        h = highspy.Highs()
        for k, v in {
            "output_flag": False,
            "presolve": "off",
            "solver": "simplex",
            "threads": 1,
        }.items():
            h.setOptionValue(k, v)
        select = restrict(X, residual)
        count = len(select)
        h.addVars(d, np.full(d, -np.inf), np.full(d, np.inf))
        h.addRows(
            count,
            residual[select] - 1,
            residual[select] + 1,
            count * d,
            np.arange(count + 1, dtype=np.int32) * d,
            np.tile(np.arange(d, dtype=np.int32), count),
            (X[select] / scale).ravel(),
        )
    rows = []
    for direction in dirs:
        endpoints = []
        for sign in (1.0, -1.0):
            a = direction * sign
            if source is None:
                cost = a / scale
                norm = np.linalg.norm(cost)
                h.changeColsCost(d, np.arange(d, dtype=np.int32), -cost / norm)
                h.run()
                if h.getModelStatus() != highspy.HighsModelStatus.kOptimal:
                    raise Unresolved("slabs")
                w = -norm * np.asarray(h.getSolution().row_dual)
                ix = np.flatnonzero(w)
                v = w[ix]
                ix = select[ix]
                if archive is not None:
                    archive.append((ix, v))
            else:
                ix, v = next(source)
                if (
                    len(ix) != len(v)
                    or np.any(ix < 0)
                    or np.any(ix >= n)
                    or not np.isfinite(v).all()
                ):
                    raise ValueError("invalid contrast")
            # Any linear combination works. Account explicitly for the part it missed.
            err = np.linalg.norm(a - v @ X[ix]) * maxnorm
            correction = v @ residual[ix] + np.sum(abs(v)) + err
            endpoints.append(
                a @ coefs
                + eps * correction
                + 2.0e-10 * (1 + np.linalg.norm(a) + np.sum(abs(v)))
            )
        hi, neglo = endpoints
        if not np.isfinite(hi + neglo) or hi + neglo < 0:
            raise Unresolved("empty")
        rows.append([0.5 * (hi - neglo), 0.5 * (hi + neglo)])
    return np.asarray(rows).T


def compact(pairs):
    i, w = zip(*pairs, strict=True)
    return {
        "starts": np.cumsum([0] + list(map(len, i))),
        "ix": np.concatenate(i),
        "dual": np.concatenate(w),
    }


def expand(data):
    starts, ix, w = data["starts"], data["ix"], data["dual"]
    for a, b in itertools.pairwise(starts):
        yield ix[a:b], w[a:b]
