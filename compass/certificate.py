"""Rational worst-case checks for a planar projection design. Standard library only."""

from fractions import Fraction as F
from itertools import combinations


def corners(ineq):
    out = set()
    for (a, b, d), (x, y, f) in combinations(ineq, 2):
        det = a * y - b * x
        if not det:
            continue
        p, q = F(d * y - b * f, det), F(a * f - d * x, det)
        if all(i * p + j * q <= h for i, j, h in ineq):
            out.add((p, q))
    return out


def norm2(p):
    # Scaled coordinates x=a*u, y=h*v with a²=4/3 and h²=8/3.
    return F(4, 3) * p[0] ** 2 + F(8, 3) * p[1] ** 2


def radius2(p, q):
    # Disk of 0,p,q. Right, obtuse or collinear triples use a diameter.
    a, b, c = sorted([norm2(p), norm2(q), norm2((p[0] - q[0], p[1] - q[1]))])
    if a + b <= c:
        return c / 4
    return a * b * c / (4 * a * b - (a + b - c) ** 2)


def worst(rows):
    # rows describe one member of each antipodal pair, both signs included below
    limits = [(x * s, y * s, 2) for x, y in rows for s in [-1, 1]]
    poly = corners(limits)
    assert len(poly) >= 4
    triples = []
    for p in poly:
        translated = [(x, y, d + x * p[0] + y * p[1]) for x, y, d in limits]
        for q in corners(limits + translated):
            triples.append((radius2(p, q), p, q))
    return len(triples), max(triples)


def example():
    # Half-gap 30 degrees. Endpoint strips weakened outwards using rational
    # 4/5 <= sqrt(2/3). The two oblique sides give the next pair exactly.
    r = F(4, 5)
    assert r * r <= F(2, 3)
    rows = [(1, r), (1, -r), (F(2, 3), F(4, 3)), (F(2, 3), F(-4, 3))]
    assert F(8, 5) ** 2 < F(8, 3)
    return rows + [(0, F(8, 5))]


def check():
    count, (value, _, _) = worst(example())
    assert value == F(3, 2)
    assert radius2((2, 0), (1, 1)) == value
    # A distinct acute triangle fits the four exact mandatory views.
    p = (0, F(3, 2))
    q = (F(4, 3), F(3, 4))
    for x, y in (p, q, (q[0], q[1] - p[1])):
        assert (2 - abs(x)) ** 2 >= y * y * F(2, 3) and abs(x) <= 2
        assert 2 * abs(x) + 4 * abs(y) <= 6
    assert norm2(q) < 4 and norm2((q[0], q[1] - p[1])) < 4
    assert radius2(p, q) > value
    return count, value, radius2(p, q)


if __name__ == "__main__":
    count, value, witness = check()
    print(
        f"{count} corner pairs. Worst squared miss {value}. Four-view obstruction {witness}."
    )
