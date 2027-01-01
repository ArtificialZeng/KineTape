"""Exact scalar minimax stop for a Lipschitz transmission ratio with a known prefix."""

from dataclasses import dataclass

LOW, HIGH, RATE = 0.5, 1.5, 10.0
CORE, EPS = 0.045, 0.003


def arc(speed, limit, distance):
    t = min(distance, abs(limit - speed) / RATE)
    return 0.5 * (
        speed + min(HIGH, max(LOW, speed + (RATE if limit > speed else -RATE) * t))
    ) * t + limit * (distance - t)


def envelope(d, distance, eps=0.0):
    """Extreme additional travel for the Cartesian product of speed and position intervals."""
    return arc(max(LOW, d - eps), LOW, distance), arc(
        min(HIGH, d + eps), HIGH, distance
    )


def minimax(d, remaining, eps=0.0):
    if not (LOW <= d <= HIGH and remaining >= 0.0 and eps >= 0.0):
        raise ValueError("invalid ratio or remaining travel")
    lo, hi = 0.0, remaining / LOW
    for _ in range(36):
        distance = 0.5 * (lo + hi)
        a, b = envelope(d, distance, eps)
        if a + b < 2 * remaining:
            lo = distance
        else:
            hi = distance
    a, b = envelope(d, hi, eps)
    return hi, max(remaining - a, b - remaining)


@dataclass
class Integral:
    x: float = CORE
    y: float = CORE
    d: float = 1.0
    error: float = 0.0

    def update(self, x, d):
        if x > self.x:
            gap = x - self.x
            self.y += 0.5 * gap * (d + self.d)
            self.error += EPS * gap + 500 * gap**3 / 12
            self.x, self.d = x, d

    def finish(self, goal):
        if self.y > goal:
            raise ValueError("past target")
        extra, tail = minimax(self.d, goal - self.y, EPS if self.x > CORE else 0.0)
        return self.x + extra, tail
