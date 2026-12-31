"""Exact checks for a five-reading example. Only the Python standard library."""

from fractions import Fraction as F


def product(a, b):
    x, y = a
    u, v = b
    return (x * u - y * v, x * v + y * u)


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def norm2(a):
    return sum(x * x for x in a)


def invertible(rows):
    """Exact elimination on a small square matrix."""
    m = [list(map(F, r)) for r in rows]
    for i in range(len(m)):
        pivot = next((j for j in range(i, len(m)) if m[j][i]), None)
        if pivot is None:
            return False
        m[pivot], m[i] = m[i], m[pivot]
        for j in range(i + 1, len(m)):
            scale = m[j][i] / m[i][i]
            m[j] = [a - scale * b for a, b in zip(m[j], m[i], strict=True)]
    return True


def verify():
    # Local samples are unit residuals about a nontrivial affine trend.
    samples = [(3, -4), (4, 3), (-5, 0), (4, -3), (3, 4)]
    weights = [F(v, 192) for v in (15, 40, 82, 40, 15)]
    columns = []
    target = (F(3), F(4))
    epsilon = F(3, 5)
    gain = F(4, 5)
    command = product((gain, 0), target)
    common = []
    for t, (a, b) in enumerate(samples, -2):
        u, v = F(a, 5), F(b, 5)
        assert u * u + v * v == 1
        columns.append([1, u, v, t * u, t * v])
        trend = (F(1) + 2 * t, F(3) - t)
        x = (trend[0] + u, trend[1] + v)
        y = product((gain, 0), x)
        common.append(product((u, -v), y))
        for direction in (-1, 1):
            z = (gain, direction * epsilon)
            bias = product((0, -direction * epsilon), trend)
            assert norm2(z) == 1
            assert norm2(minus(minus(y, product(z, x)), bias)) == epsilon**2
            assert norm2(minus(product(z, command), target)) == 9
    # A unique strictly positive barycentric representation needs every sample.
    assert invertible(columns) and min(weights) > 0

    def combine(rows):
        return tuple(
            sum(w * v for w, v in zip(weights, col, strict=True))
            for col in zip(*rows, strict=True)
        )

    assert combine(columns) == (1, 0, 0, 0, 0)
    assert combine(common) == (gain, 0)
    assert gain**2 + epsilon**2 == 1
    # The ideal commands for the two possible unit gains are six apart.
    ideals = [product((gain, e), target) for e in (epsilon, -epsilon)]
    assert norm2(minus(*ideals)) == 36
    assert norm2(command) == 16
    return True


if __name__ == "__main__":
    verify()
    print("Five essential samples, one shared transcript, exact minimax error 3.")
