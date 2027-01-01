"""One bounded-error range in a relaxed cargo corridor. All positions are complex."""


def optimal_pose(capture, goal, allowance, upper, minimum=0.5):
    """Farthest normalized radius when the upper load must be near [minimum*G,G]."""
    if upper <= 0 or allowance < 0 or not 0 <= minimum <= 1:
        raise ValueError("invalid corridor")
    a, b = capture + minimum * goal / upper, capture + goal / upper
    best = max((a, b), key=abs)
    return best + (allowance / upper) * (best / abs(best) if best else 1.0)


def minimax(distance, lower, upper, radius, eta):
    """Best possible worst-case error with free sensor alignment and free endpoints."""
    if not (0 < lower <= upper) or min(distance, radius, eta) < 0:
        raise ValueError("invalid range problem")
    gap = upper - lower
    if radius:
        gap = min(gap, 2 * eta / radius)
    return distance * gap / (2 * lower + gap)


def aligned_action(goal, lower, upper, radius, offset, reading, eta):
    """Optimal normalized endpoint for a bounded error and r(h)=radius*(h-offset)."""
    if not (0 < lower <= upper and offset <= lower and radius > 0 and eta >= 0):
        raise ValueError("invalid aligned range")
    a = max(lower, offset + (reading - eta) / radius)
    b = min(upper, offset + (reading + eta) / radius)
    if b < a - 1e-12:
        raise ValueError("inconsistent measurement")
    return 2 * goal / (a + b)
