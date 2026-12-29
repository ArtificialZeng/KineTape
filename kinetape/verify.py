"""Check conditional rollout data by independent, all-pairs local enumeration.

Only the initial state, controls, model, and reward callback are trusted. No
Rust calls, compiler statistics, precomputed neighbor indices, or intermediate
states from the reference trajectory enter the proof.
"""

from operator import index

import numpy as np


def _int(x):
    if isinstance(x, (bool, np.bool_)):
        raise ValueError("expected integer, got boolean")
    return index(x)


def _score(x):
    x = _int(x)
    if not -(1 << 63) <= x < 1 << 63:
        raise ValueError("reward outside signed 64-bit range")
    return x


def _vector(x, size):
    a = np.asarray(x)
    if a.shape != (size,) or a.dtype.kind not in "iuf":
        raise ValueError("invalid vector shape or type")
    a = np.array(a, dtype=np.float64, copy=True)
    if not np.isfinite(a).all():
        raise ValueError("nonfinite vector")
    a.setflags(write=False)
    return a


def _partition(rows, k, convert, where):
    # Two cubes intersect iff their fixed bits agree on the shared support.
    # Disjoint cubes cover the universe iff their volumes sum to 2**k.
    groups = {}
    volume = 0
    result = []
    for care, on, value in rows:
        care, on = _int(care), _int(on)
        if care < 0 or care.bit_length() > k or on < 0 or on & ~care:
            raise ValueError(f"invalid row mask at {where}")
        group = groups.setdefault(care, set())
        if on in group:
            raise ValueError(f"duplicate row at {where}")
        group.add(on)
        volume += 1 << (k - care.bit_count())
        result.append((care, on, convert(value)))
    if volume != 1 << k:
        raise ValueError(f"incorrect partition volume at {where}")
    seen = []
    for care, group in groups.items():
        for previous, vals in seen:
            common = previous & care
            if not {v & common for v in vals}.isdisjoint(v & common for v in group):
                raise ValueError(f"overlapping rows at {where}")
        seen.append((care, group))
    return result


def _close(a, b, r):
    dx = float(a[0]) - float(b[0])
    dy = float(a[1]) - float(b[1])
    return dx*dx + dy*dy <= r*r


def _inputs(frame, i, bit, r):
    # Only *visible* alternatives can change the neighbor list, including
    # presence/absence. Every invisible alternative gives the same omission.
    scope = bit
    own = frame[i]
    for care, _, _ in own:
        scope |= care
    candidates = []
    for j, other in enumerate(frame):
        if i == j:
            continue
        visible = []
        for care, on, p in other:
            if any(((on ^ y) & care & c) == 0 and _close(p, s, r)
                   for c, y, s in own):
                scope |= care
                visible.append((care, on, p))
        if visible:
            candidates.append((j, visible))
    return scope, candidates


def _check(rows, scope, x, expected, where):
    # A row may introduce bits outside the true input scope. Compare every
    # compatible row, including those where such bits are set.
    for care, on, actual in rows:
        if (x ^ on) & care & scope:
            continue
        if isinstance(actual, np.ndarray):
            actual = actual.tobytes()
        if actual != expected:
            raise ValueError(f"{where} mismatch for local mask {x:#x}")


def verify(tape, switches, reward, program, max_calls=1_000_000):
    """Verify all masks by induction, returning the number of model calls.

    The caller supplies a deterministic pure local model and additive reward.
    A missing callback or a callback result of None means zero. Program must
    be a decoded dictionary of k, frames and rewards. Statistics are ignored.
    Verification can take exponentially more calls than compilation. A budget
    failure raises ValueError and gives no partial guarantee.
    """
    try:
        return _verify(tape, switches, reward, program, _int(max_calls))
    except (TypeError, KeyError, IndexError, AttributeError, OverflowError) as e:
        raise ValueError(f"malformed rollout or model data: {e}") from e


def _verify(tape, switches, reward, program, max_calls):
    k = len(switches)
    if k > 64 or _int(program["k"]) != k or max_calls < 0:
        raise ValueError("invalid switch count or verification budget")
    n, h, d, r = tape.n, tape.h, tape.d, float(tape.r)
    if not 1e-100 <= r <= 1e100:
        raise ValueError("invalid interaction radius")

    def state(x):
        s = _vector(x, d)
        if max(abs(float(s[0])), abs(float(s[1]))) / r > 1e12:
            raise ValueError("coordinate outside supported range")
        return s

    edits = {}
    for b, group in enumerate(switches):
        for e in group:
            t, i = _int(e.t), _int(e.i)
            if not (0 <= t < h and 0 <= i < n) or (t, i) in edits:
                raise ValueError("invalid or overlapping edits")
            edits[t, i] = (1 << b, _vector(e.action, tape.actions.shape[2]))

    frames, rewards = program["frames"], program["rewards"]
    if len(frames) != h + 1 or len(rewards) != h:
        raise ValueError("invalid time dimension")

    def read(batch, convert, name):
        if len(batch) != n:
            raise ValueError(f"invalid agent dimension in {name}")
        return [_partition(rows, k, convert, f"{name}/{j}") for j, rows in enumerate(batch)]

    current = read(frames[0], state, "initial")
    for i, own in enumerate(current):
        _check(own, 0, 0, tape.states[0, i].tobytes(), f"initial/{i}")

    calls = 0
    for t in range(h):
        following = read(frames[t+1], state, f"state/{t+1}")
        scores = read(rewards[t], _score, f"reward/{t}")
        for i, own in enumerate(current):
            bit, alt = edits.get((t, i), (0, None))
            scope, candidates = _inputs(current, i, bit, r)
            if calls + (1 << scope.bit_count()) > max_calls:
                raise ValueError(f"max_calls exceeded at tick {t} agent {i}")
            x = scope
            while True:
                s = next(p for care, on, p in own if x & care == on)
                a = alt if x & bit else tape.actions[t, i]
                near = [(j, p) for j, rows in candidates for care, on, p in rows
                        if x & care == on and _close(p, s, r)]
                ids = np.array([j for j, _ in near], dtype=np.intp)
                neighbors = np.array([p for _, p in near], dtype=np.float64).reshape(-1, d)
                args = (t, i, s, a, ids, neighbors)
                new = state(tape.model.step(*args))
                calls += 1
                points = None if reward is None else reward(*args, new)
                points = 0 if points is None else _score(points)
                _check(following[i], scope, x, new.tobytes(), f"state/{t+1}/{i}")
                _check(scores[i], scope, x, points, f"reward/{t}/{i}")
                if x == 0:
                    break
                x = (x - 1) & scope
        current = following
    return calls
