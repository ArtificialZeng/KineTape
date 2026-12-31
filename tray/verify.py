"""Check the saved matrix certificates as exact rationals, without a solver."""

import json
from fractions import Fraction
from pathlib import Path


def verify(row, limits):
    X, y = row["Z"], row["y"]
    x = row["load"]
    assert len(X) == len(y) > 0 and len(x) == len(limits) == 10
    # Project a rounded primal point back into the declared closed box.
    m = min(1 / limits[0][0], max(1 / limits[0][1], x[0]))
    z = [m] + [
        min(m * hi, max(m * lo, xj))
        for xj, (lo, hi) in zip(x[1:], limits[1:], strict=True)
    ]
    upper = max(
        abs(t - sum(a * b for a, b in zip(v, z, strict=True)))
        for t, v in zip(y, X, strict=True)
    )
    # Any signed sum of the rows with l1 norm <= 1 gives a lower bound.
    weights = row["weights"]
    assert weights and all(0 <= k < len(y) for k, _ in weights)
    scale = max(1, sum(abs(w) for _, w in weights))
    v = [sum(w * X[k][j] for k, w in weights) / scale for j in range(10)]
    rhs = sum(w * y[k] for k, w in weights) / scale
    unit = v[0] + sum(
        max(a * lo, a * hi) for a, (lo, hi) in zip(v[1:], limits[1:], strict=True)
    )
    lower = rhs - max(unit / r for r in limits[0])
    if not 0 <= upper - lower < Fraction(1, 10**7):
        raise ArithmeticError("certificate did not close")
    return lower, upper


def check():
    path = Path(__file__).with_name("watch_data") / "witness.json"
    d = json.loads(path.read_text(), parse_float=Fraction)
    for row in d["windows"]:
        lo, hi = verify(row, d["limits"])
        threshold = d["threshold"]
        if lo > threshold:
            state = "excluded"
        elif hi <= threshold:
            state = "feasible in relaxation"
        else:
            raise ArithmeticError("threshold not determined")
        yield row["clock"], float(lo), float(hi), state


if __name__ == "__main__":
    for t, lower, upper, label in check():
        print(f"{t:4d} ms   [{lower:.10f}, {upper:.10f}]   {label}")
