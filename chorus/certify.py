"""Fixed-point quaternion enclosure. Standard library, no simulator or optimizer."""

import json
from functools import cache
from itertools import combinations, combinations_with_replacement
from math import factorial, isqrt
from pathlib import Path

D = 10**30
ORDER = 3
ZERO = (0, 0, 0, 0)
ONE = (D, 0, 0, 0)
# Covers coefficient construction and product truncation per pulse (see BOUND.md).
GUARD = D // 10**16


def require(ok):
    if not ok:
        raise ArithmeticError("Enclosure condition failed")


def ceil(n, d):
    return -((-n) // d)


def norm(q):
    return 1 + isqrt(sum(x * x for x in q))


def mul(p, q):
    a, b, c, d = p
    w, x, y, z = q
    return (
        (a * w - b * x - c * y - d * z) // D,
        (a * x + b * w + c * z - d * y) // D,
        (a * y - b * z + c * w + d * x) // D,
        (a * z + b * y - c * x + d * w) // D,
    )


def add(q, r):
    return tuple(a + b for a, b in zip(q, r, strict=True))


def unit(v):
    s = isqrt(sum(x * x for x in v))
    require(D <= s <= 4 * D and max(map(abs, v)) <= 3 * D)
    return tuple(x * D // s for x in v)


def axes():
    g = (D + isqrt(5 * D * D)) // 2
    return [
        unit(v)
        for v in [(0, D, g), (0, D, -g), (D, g, 0), (D, -g, 0), (g, 0, D), (g, 0, -D)]
    ]


def atan_inv(n):
    # Omitted alternating tail has magnitude < 1/D for n >= 5.
    return sum((-1) ** k * (D // ((2 * k + 1) * n ** (2 * k + 1))) for k in range(32))


PI = 16 * atan_inv(5) - 4 * atan_inv(239)
AXES = axes()


def rotation(v, z):
    require(abs(z) <= 2 * D)
    t = [D] + [
        (-1) ** (k // 2) * z**k // (factorial(k) * D ** (k - 1)) for k in range(1, 53)
    ]
    s = sum(t[1::2])
    return (sum(t[::2]), *(s * x // D for x in v))


@cache
def factor(j, angle, percent):
    z = angle * (D // (2 * 10**12))
    v = AXES[j]
    a = [rotation(v, z)]
    # D is divisible by 2*10^12*100, so the scaled half angle is exact.
    r = z * percent // 100
    require(abs(r) * 20 <= D)
    h = (0, *(r * x // D for x in v))
    for k in range(1, ORDER + 1):
        a.append(tuple(x // k for x in mul(a[-1], h)))
    return a, [
        ceil(abs(r) ** k, D ** (k - 1) * factorial(k)) for k in range(ORDER + 1, 0, -1)
    ]


def enclose(pulses, live, percent):
    mon = [s for k in range(ORDER + 1) for s in combinations_with_replacement(live, k)]
    index = {s: i for i, s in enumerate(mon)}
    # For each source monomial, output slots when multiplying by x_j^k.
    routing = {
        j: [
            [index[tuple(sorted(s + (j,) * k))] for k in range(ORDER + 1 - len(s))]
            for s in mon
        ]
        for j in live
    }
    poly = [ONE] + [ZERO] * (len(mon) - 1)
    error = 0
    for j, theta in pulses:
        if j not in live:
            continue
        parts, tail = factor(j, theta, percent)
        new = [ZERO] * len(mon)
        weight = 0
        for q, s, slots in zip(poly, mon, routing[j], strict=True):
            mag = norm(q)
            weight += mag
            error += ceil(mag * tail[len(s)], D)
            for k, lane in enumerate(slots):
                new[lane] = add(new[lane], mul(q, parts[k]))
        require(weight <= 100 * D)
        poly = new
        error += GUARD
    goal = rotation(unit((D, 2 * D, 3 * D)), 37 * PI // 360)
    dist = min(norm(add(poly[0], tuple(sign * x for x in goal))) for sign in (-1, 1))
    rest = sum(norm(q) for q in poly[1:])
    diff = dist + rest + error + GUARD
    # For chord distance c, angle <= 2c/(1-c^2/4). Use pi > 3.14159.
    require(diff < D)
    bound = ceil(8 * diff * D * 180 * 10**5 * 10**9, (4 * D * D - diff * diff) * 314159)
    return {
        "live": "".join(map(str, live)),
        "nanodegrees": bound,
        "nominal": dist,
        "terms": rest,
        "remainder": error + GUARD,
    }


def verify(pulses, minimum, percent):
    require(0 < percent <= 2 and 2 <= minimum <= 6)
    require(
        all(
            type(i) is int and 0 <= i < 6 and type(a) is int and abs(a) <= 4 * 10**12
            for i, a in pulses
        )
    )
    require(all(sum(a for i, a in pulses if i == j) == 0 for j in range(6)))
    rows = [
        enclose(pulses, s, percent)
        for k in range(minimum, 7)
        for s in combinations(range(6), k)
    ]
    limit = max(r["nanodegrees"] for r in rows)
    require(limit <= 250000000)
    return {"percent": percent, "worst_nanodegrees": limit, "cases": rows}


def main():
    import sys

    file = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).with_name("pulses.json")
    )
    obj = json.loads(file.read_text())
    print(
        json.dumps(
            {"7": verify(obj["7"], 5, 2), "57": verify(obj["57"], 2, 1)}, indent=2
        )
    )


if __name__ == "__main__":
    main()
