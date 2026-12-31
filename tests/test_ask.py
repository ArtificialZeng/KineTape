from itertools import product

import pytest

from ask.anonymous import shuffle_menu
from ask.synthesis import Menu, lookup


def test_exact_queries_and_boundary_inside_the_box():
    assert Menu([{0: 0}, {1: 0}], [(0, 1), (2, 3)]).solve()["depth"] == 0
    one = Menu([{0: 0}, {1: 1}], [(0, 2), (0, 0)])
    plan = one.solve()
    assert plan["depth"] == 1
    assert lookup(plan, 0) == ("stop", 0)
    assert lookup(plan, 8) == ("stop", 1)
    with pytest.raises(ValueError):
        lookup(plan, -1)
    # Reading any two equal interior values leaves the third on either side.
    assert Menu([{i: 0} for i in range(3)], [(0, 2)] * 3).solve() is None
    assert Menu([{i: 0} for i in range(3)], [(0, 2)] * 3, eps=1).solve()["depth"] <= 2


def test_decision_vs_required_effort():
    # Three test-only stations. Exact picking needs two, execution needs three.
    rows = [{0: 8, 1: 10}, {0: 5, 2: 13}, {0: 2, 3: 16}]
    intervals = [(1, 13)] + [(-1, 1)] * 3
    assert Menu(rows, intervals).solve()["depth"] == 2
    assert Menu(rows, intervals, require_terms=True).solve() is None
    assert Menu(rows, intervals, require_terms=True, defer=1).solve()["depth"] == 2


def test_no_label_or_fixed_query_order_needed():
    menu, keys, actions = shuffle_menu(position=7)
    plan = menu.solve()
    assert plan["first"] == keys[0]
    for i, x in enumerate(range(290, 1131, 120)):
        mode, j = lookup(plan, 4 * x)
        assert mode == "read" and j == keys[i + 1]
        for sign in [-1, 1]:
            pick = menu.winner({keys[0]: 4 * x, j: 80 * sign})
            assert actions[pick] == (i, sign < 0)


def test_crossing_tolerances_and_pressure():
    np = pytest.importorskip("numpy")
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from ask.fixture import HEIGHT, geometry, terminal
    from ask.route import CENTERS, DELTA, WEIGHT, M, P, Q, scores

    xy, base = geometry()
    for station, test in product(range(M), [False, True]):
        forces = terminal(station, test, len(xy))
        assert forces.sum() == pytest.approx(WEIGHT)
        np.testing.assert_allclose(forces @ xy, [0, 0], atol=1e-12)
        assert HEIGHT * base[0] + P[station] < Q[station]
        x = np.full(M, DELTA)
        x[station] = -DELTA if test else DELTA
        s = scores(CENTERS[station], x)
        assert s[station, int(test)] == pytest.approx(s.min())
        assert np.sort(s.ravel())[1] - s.min() == pytest.approx(DELTA)


def test_box_regret_against_vertices():
    np = pytest.importorskip("numpy")
    pytest.importorskip("mujoco")
    pytest.importorskip("scipy")
    from ask.policy import HEIGHT, decide

    ids = np.array([[0, 1, 3], [1, 2, 3], [1, 2, 4], [0, 3, 4]])
    p = np.array([[4, 3, 2], [2, 3, 1], [1, 1, 3], [1, 3, 2]])
    box = np.array([[2.0, 1.0, 3.0, 2.0, 1.0], [7.0, 8.0, 5.0, 4.0, 5.0]])
    costs = np.array([(np.array(v)[ids] + p).max(axis=1) for v in product(*box.T)])
    regret = (costs - costs.min(axis=1, keepdims=True)).max(axis=0)
    i, r, _ = decide(box / HEIGHT, ids, p)
    assert r == pytest.approx(regret.min())
    assert regret[i] == pytest.approx(r)


def test_minimum_execution_frontier():
    from fractions import Fraction

    from ask.frontier import execute, uniform_mean

    assert uniform_mean(0) == Fraction(13, 6)
    assert uniform_mean(Fraction(3, 4)) == Fraction(193, 96)
    m = 4
    for h, eps in product(range(6 * (m - 1) * 4 + 1), (0, 0.25, 0.75)):
        g = h / 4
        for x in product((-1, 0, 1), repeat=m):
            log = []

            def read(i, log=log, x=x):
                log.append(i)
                return x[i]

            index, gate, local = execute(m, eps, lambda g=g: g, read)
            assert (gate, local) == (g, x[index])
            peaks = [max(g - 1 - 3 * k, 3 * k + x[k]) for k in range(m)]
            assert peaks[index] <= min(peaks) + eps
            third = False
            for j in range(m - 1):
                t = g - 6 * j - 4
                if abs(t) < 1 - eps and x[j + 1] > t + eps:
                    third = True
                    assert log == [j + 1, j]
            assert len(log) == 1 + third
