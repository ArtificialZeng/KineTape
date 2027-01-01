from itertools import combinations
from types import SimpleNamespace

import numpy as np
import pytest

from beam.gate import EPS, budget, interval, planned, risk
from beam.learn import discrepancy
from beam.plan import APPROACH, lift
from beam.report import groups, rows
from cove.policy import HMAX, HMIN, position
from moor.plan import xy
from sounding.policy import ray
from spindle.policy import Wait


def valid(s, seq, d, tol):
    hi = HMAX
    for j in seq:
        floor = max(HMIN, s.threshold[j] - EPS / s.gain[j])
        if floor < hi and risk(floor, hi, d) > tol + 1e-12:
            return False
        hi = min(hi, s.threshold[j] + EPS / s.gain[j])
    return risk(HMIN, hi, d) <= tol + 1e-12


@pytest.mark.parametrize("e", [0.0, 0.01, 0.055, 0.14])
def test_constant_gain_lower_bound_is_reached(e):
    d, tol = 20, 1
    count = budget(d, tol, e)
    if np.isinf(count):
        assert e >= HMIN * tol / (d - tol)
        return
    ratio = (d + tol) / (d - tol)
    hi = HMAX
    for _ in range(count):
        assert risk(HMIN, hi, d) > tol
        threshold = hi / ratio + e
        assert risk(threshold - e, hi, d) == pytest.approx(tol)
        hi = threshold + e
    assert risk(HMIN, hi, d) <= tol + 1e-12


def test_empty_and_impossible_policies():
    assert budget(0, 1, 0) == 0
    assert np.isinf(budget(20, 1, 1))
    with pytest.raises(ValueError):
        budget(20, 0, 1)


def test_shortest_schedule_against_exhaustive_subsequences():
    rng = np.random.default_rng(4540)
    for _ in range(32):
        s = SimpleNamespace(
            gain=rng.uniform(0.005, 0.05, 9), threshold=rng.uniform(1.4, 6.5, 9)
        )
        d, tol = 20, rng.uniform(3, 8)
        plan, possible = planned(s, d, tol, False)
        brute = next(
            (
                seq
                for n in range(10)
                for seq in combinations(range(9), n)
                if valid(s, seq, d, tol)
            ),
            None,
        )
        assert possible == (brute is not None)
        if possible:
            assert len(plan) == len(brute)
            assert valid(s, plan, d, tol)
        else:
            assert len(plan) == 9


def mechanism():
    return SimpleNamespace(
        law=SimpleNamespace(
            cargo=np.array([1, 0.8j, 0.04, 0.08j]),
            lin=np.array([0.03j, 0.02, 0.04j, -0.02j]),
            z=np.eye(4) * 0.04,
        ),
        body=SimpleNamespace(
            center=0.09 + 0.01j,
            slopes=np.array([0.05, 0.09j, 0.4, 0.1j]),
            delta=0.035 + 0.006j,
            h=None,
            site=0,
            parent=np.arange(4) - 1,
        ),
        pickup=np.array([0.02, 0.02, 0.01, 0, 0]),
        last=np.array([0.06, 0.01, -0.01, 0.04, 0.02]),
    )


@pytest.mark.parametrize("angle", [0.0, 0.29, -0.34])
def test_signal_zero_and_exact_arrival_at_each_hypothetical_mass(angle):
    k = mechanism()
    goal = 0.015 - 0.013j
    t, q, gain, phi = lift(k, goal, angle, 480)
    assert gain > 0.02
    np.testing.assert_allclose(q[0], k.last[1:], atol=1e-9)
    active = t >= APPROACH
    u, v = ray(k, q[active])
    axis = np.exp(-1j * angle)
    h = (v * axis).real / (u * axis).real
    assert np.all(np.diff(h) < 0)
    np.testing.assert_allclose(h[[0, -1]], [HMAX, HMIN], atol=1e-6)
    np.testing.assert_allclose(
        h * (np.exp(1j * phi[active]) * u - position(k)), goal, atol=1e-9
    )
    # Every prior negative and the terminal positive include the correct ratio.
    last = 50
    probes = [(j, a, j == last) for j, a in enumerate(q[active][: last + 1])]
    lo, hi = interval(k, axis.conjugate(), probes)
    assert lo <= h[last] <= hi
    with pytest.raises(Wait):
        interval(k, -axis.conjugate(), probes)


def test_disagreement_bounds_intermediate_headings_and_mass_ratios():
    a, b = mechanism(), mechanism()
    a.law.cargo[0] += 0.021j
    a.body.delta += 0.0006 + 0.0004j
    turn, goal = 0.31, -0.02j
    bound = discrepancy(a, b, goal, turn)
    p = np.linalg.pinv(xy(b.law.cargo).T)
    rot = np.exp(1j * (b.pickup[0] + np.linspace(0, turn, 505)))
    for h in np.linspace(HMIN, HMAX, 37):
        q = xy((position(b) + goal / h) / rot / b.body.delta - 1) @ p.T
        miss = h * (a.body.delta * rot * (1 + q @ a.law.cargo) - position(a)) - goal
        assert max(abs(miss)) <= bound + 1e-12


def test_cohort_units_and_absorbing_sensor():
    data = rows()
    assert len(data) == 208 and len(groups(data)) == 156
    for r in data:
        for key in ["task", "stationary", "dense", "fine", "force9"]:
            a = r.get(key, {})
            if "pulses" not in a:
                continue
            pulses = a["pulses"]
            assert pulses[-1] == a["scan_ticks"]
            assert len(pulses) == a["reads"] <= a["planned"] <= 351
            assert (
                all(t % 4 == 0 for t in pulses) and min(np.diff(pulses), default=4) >= 4
            )
            assert a["queries"] == 0
