import numpy as np
import pytest

from cove.bound import aligned_action, minimax, optimal_pose
from cove.identify import LIMIT, reroot, root_tree, sensor_rows
from cove.paths import inverse, lift
from cove.policy import radius
from cove.report import groups, result, rows, wins
from cove.study import cases, score
from moor.infer import Law
from spindle.policy import Wait, ancestry


@pytest.mark.parametrize("eta", [0, 0.004, 0.6])
@pytest.mark.parametrize("progress", [0.0, 0.5])
def test_tight_one_shot_envelope(eta, progress):
    low, high = 1.4, 6.5
    c, goal, rho = 0.045j - 0.023, 0.020, 0.012
    q = optimal_pose(c, goal, rho, high, progress)
    displacement = high * (q - c)
    assert abs(
        displacement - np.clip(displacement.real, progress * goal, goal)
    ) == pytest.approx(rho)
    for h in np.linspace(low, high, 19):
        z = h * (q - c)
        assert abs(z - np.clip(z.real, 0, goal)) <= rho + 1e-12
    rad, off = abs(q), -0.7
    risk = minimax(goal, low, high, rad, eta)
    second = min(high, low + 2 * eta / rad)
    shared = rad * ((second + low) / 2 - off)
    z = aligned_action(goal, low, high, rad, off, shared, eta)
    for h in (low, second):
        assert abs(shared - rad * (h - off)) <= eta + 1e-12
        assert abs(h * z - goal) == pytest.approx(risk)
    for h in np.linspace(low, high, 81):
        for error in [-eta, 0.0, eta]:
            cmd = aligned_action(
                goal, low, high, rad, off, rad * (h - off) + error, eta
            )
            assert abs(h * cmd - goal) <= risk + 1e-12


def test_uninformative_or_folded_range():
    assert minimax(20, 2, 3, 0, 0) == 4
    with pytest.raises(Wait, match="ambiguous"):
        radius(1.0, 3.0, 1.0)
    with pytest.raises(ValueError):
        aligned_action(1, 1, 3, 2, -1, 9, 0.1)


def test_sensor_root_identity_and_reversal():
    parent = np.array([2, 2, -1, -1, 0])
    v = np.array([0.1, 0.2j, 0.1 + 0.1j, -0.07j, -0.15 + 0.08j])
    alpha = 31.0
    path = ancestry(parent).astype(float)
    masses = np.arange(1.0, 7.0) / 21.0
    f = path.T @ masses[:-1]
    centered = path.T @ (masses[:-1, None] * path) - np.outer(f, f)
    w = -f * v
    z = alpha * np.outer(v.conj(), v) * centered
    recovered, d, scale = root_tree(z, w)
    np.testing.assert_array_equal(recovered, parent)
    np.testing.assert_allclose(d, alpha * (1 - f) / f)
    assert scale == pytest.approx(alpha)
    for k in range(-1, len(v)):
        reverse, site = reroot(parent, k)
        recovered, tip = reroot(reverse, site)
        assert tip == k
        np.testing.assert_array_equal(recovered, parent)


def test_saturated_windows_do_not_leak_into_fit():
    x = np.zeros((400, 7))
    a = np.zeros(398, dtype=complex)
    before, times = sensor_rows(x, a, indexed=True)
    a[199] = LIMIT * 1j
    after, t = sensor_rows(x, a, indexed=True)
    assert len(after) < len(before)
    np.testing.assert_array_equal(t, times[abs(times - 200) > 17])


def test_lift_matches_moving_world_target():
    b = np.array([0.8 + 0.2j, 0.5j, 0.5 - 0.3j])
    e = Law(
        b, np.array([0.01j, 0.1j, -0.07j]), np.eye(3) * 0.2, np.zeros(3), None, 1, 0
    )
    p = inverse(b)
    t = np.linspace(0, 1, 181)
    w = 1 + (0.12 + 0.07j) * t
    y = np.outer(np.sin(t * 3), np.cross(b.real, b.imag) * 0.4)
    path, end = lift(e, y, w, 0, p)
    assert abs(end) > 1e-3
    np.testing.assert_allclose(abs(1 + path @ b), abs(w), atol=1e-9)
    np.testing.assert_allclose((1 + path[-1] @ b) * np.exp(1j * end), w[-1], atol=1e-9)


def test_early_breach_counts_even_if_both_endpoints_are_perfect():
    r = {"start": [0, 0], "goal": [0.02, 0], "turn": 0.2, "phi": 0}
    path = np.zeros((600, 3))
    path[1, 2] = 0.02001
    path[2:, 1] = 0.02
    path[300:, 0] = 0.2
    scores = score(path, 300, r)
    assert scores["motion"] and not scores["success"]


def test_frozen_draw_units_and_pair_scoring():
    data = rows()
    assert [(r["seed"], r["kind"], r["layout"], r["noise"]) for r in data] == list(
        cases()
    )
    assert len(groups(data)) == 156
    assert len(data) == 208
    assert all(result(r, "guided").get("queries", 0) <= 1 for r in data)
    assert not wins(
        [{"guided": {"success": True}}, {"guided": {"success": False}}], "guided"
    )


def test_unaligned_monotone_range_and_required_clearance():
    from cove.bound import allowance_needed, fixed_pose

    r, eta, l, h = 53.0, 4.0, 1.4, 6.5
    allowance = allowance_needed(20, 1, l, h, r, eta)
    assert allowance > 0
    assert minimax(20, l, h, r + allowance / h, eta) == pytest.approx(1)
    assert fixed_pose(20, l, h, r, 0.3, 0, eta) == pytest.approx(
        minimax(20, l, h, r, eta)
    )
    shape = np.linspace(l, h, 600)
    readings = r * np.hypot(shape - 0.3, 1.9)
    match = abs(readings[:, None] - readings) <= 2 * eta
    ratio = 20 * abs(shape[:, None] - shape) / (shape[:, None] + shape)
    bound = fixed_pose(20, l, h, r, 0.3, 1.9, eta)
    assert bound - 0.06 < ratio[match].max() <= bound
