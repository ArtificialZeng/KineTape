"""Algebraic obstructions, differential checks, single point recovery and outcomes."""

import json
from itertools import product

import numpy as np
import pytest

from fingertip.exact import decode, derivative, point, recover, witness
from fingertip.identify import blocks, discover, ranked
from fingertip.report import ROOT, load, summary


@pytest.mark.parametrize("degree", [3, 4])
def test_sharp_fixed_reference_examples(degree):
    axes, key = witness(degree)
    a = tuple(range(len(axes)))
    b = (1, 0, *a[2:])
    for multi in product(range(degree), repeat=len(axes)):
        if sum(multi) < degree:
            np.testing.assert_array_equal(
                derivative(axes, a, multi), derivative(axes, b, multi)
            )
    assert np.linalg.norm(derivative(axes, a, key) - derivative(axes, b, key)) == 1


def chain():
    rng = np.random.default_rng(558)
    n = 5
    w = rng.normal(size=(n, 3))
    w /= np.linalg.norm(w, axis=1, keepdims=True)
    w *= rng.uniform(0.78, 1.05, (n, 1))
    c = rng.normal(size=(n, 3)) * 0.23
    return np.array([0.17, -0.09, 0.12]), (3, 2, 0, 4, 1), w, c


def test_finite_queries_and_terminal_obstruction():
    x, order, w, c = chain()
    n = len(order)
    step = 0.36
    delta = np.linspace(-0.25, 0.17, n)
    minus, plus = (
        np.array([point(x, order, w, c, z) for z in sign * step * np.eye(n)])
        for sign in (-1, 1)
    )
    wr, cr, orders = decode(x, minus, plus, step, delta, point(x, order, w, c, delta))
    assert orders == [order]
    np.testing.assert_allclose(wr, w, atol=1e-12)
    np.testing.assert_allclose(np.cross(cr - c, w), 0, atol=1e-12)
    last = order[-1]
    c[last] = x
    u = delta.copy()
    u[last] += 1
    np.testing.assert_allclose(point(x, order, w, c, u), point(x, order, w, c, delta))
    minus[last] = plus[last] = x
    with pytest.raises(ValueError, match="invisible"):
        recover(x, minus, plus, step)


def test_zero_cost_order_from_second_derivatives():
    x, order, w, c = chain()
    j = np.cross(w, x - c)
    h = np.zeros((len(w), len(w), 3))
    for i in order:
        for k in order[order.index(i) :]:
            h[i, k] = h[k, i] = np.cross(w[i], j[k])
    cost, seq, ang = ranked(j, h)[0]
    assert seq == order and cost < 1e-25
    np.testing.assert_allclose(ang, w[list(seq)], atol=1.0e-12)


def test_analytic_pose_derivative_and_line_gauge():
    p, order, w, c = chain()
    x = np.r_[p, w.ravel(), c.ravel()]
    q = np.array([np.linspace(-0.4, 0.2, len(order)), np.zeros(len(order))])
    _, a, _, b = blocks(x, q)

    def response(z):
        y, _, g, _ = blocks(z, q)
        return np.r_[y.ravel(), g]

    h = 2.0e-6
    jac = np.stack(
        [(response(x + h * e) - response(x - h * e)) / (2 * h) for e in np.eye(len(x))],
        axis=1,
    )
    np.testing.assert_allclose(np.vstack([a.reshape(-1, len(x)), b]), jac, atol=5.0e-9)


def test_mixed_motion_to_unseen_pose():
    x, order, w, c = chain()
    q = np.random.default_rng(194).normal(0, 0.045, (125, len(w)))
    p = np.array([point(x, order, w, c, z) for z in q])
    b, rms, _, _ = discover(q, p)[0]
    assert tuple(b.motors) == order and rms < 1.0e-10
    z = np.linspace(-0.34, 0.21, len(w))
    np.testing.assert_allclose(
        b.forward(z)[0][-1], point(x, order, w, c, z), atol=1.0e-8
    )


def test_archived_stops_and_controls():
    rows = load()
    assert len(rows) == 21
    for row in rows:
        assert row["active"]["seconds"] == row["matched"]["seconds"]
        assert row["active"]["attempts"][0] == row["short"]["attempts"][0]
        assert all(not a["ready"] for a in row["active"]["attempts"][:-1])
    report = summary(rows)
    assert report == json.loads((ROOT / "scores.json").read_text())
    assert report["active"]["pass"] == 17 and report["active"]["pass_if_forced"] == 19
