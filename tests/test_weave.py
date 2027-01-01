import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from weave.grip import summary
from weave.identify import forward, matvec, tree
from weave.load import design
from weave.report import aggregate


def sample():
    rng = np.random.default_rng(4231)
    w = Rotation.random(5, random_state=rng).apply([0.0, 0.0, 1.0])
    h = np.cross(w, rng.normal(size=w.shape))
    q = rng.uniform(-0.45, 0.45, (128, 5))
    R = Rotation.random(len(q), random_state=rng).as_matrix()
    return w, h, q, R


def test_mixed_terms_locate_ancestry_in_both_directions():
    w, h, _, _ = sample()
    p = np.array([4, 0, 4, 1, -1])
    reach = np.zeros((5, 5), bool)
    for j in range(5):
        i = p[j]
        while i != -1:
            reach[i, j] = True
            i = p[i]
    np.testing.assert_array_equal(tree(reach), p)
    for i, j in zip(*np.triu_indices(5, 1), strict=True):
        pairs = np.array([[1.0, 1.0], [-1.0, 1.0], [1.0, -1.0], [-1.0, -1.0]])
        q = np.zeros((4, 5))
        q[:, [i, j]] = 0.22 * pairs
        y = forward(q, p, h, w)
        cross = (y[0] - y[1] - y[2] + y[3]) / (4 * np.sin(0.22) ** 2)
        truth = (
            np.cross(w[i], h[j])
            if reach[i, j]
            else np.cross(w[j], h[i])
            if reach[j, i]
            else np.zeros(3)
        )
        np.testing.assert_allclose(cross, truth, atol=1.0e-11)
    reach[3, 4] = True
    assert tree(reach) is None


def test_refinement_jacobian_against_finite_motion():
    w, h, q, R = sample()
    c = np.array([0.2, -0.4, 0.3])
    p = np.array([-1, 0, 1, 0, 3])
    z, G = forward(q, p, h, w, R, c)
    dx = np.random.default_rng(45).normal(0, 1.0e-7, G.shape[-1])
    a = dx[3:].reshape(-1, 4)
    turn = Rotation.from_rotvec(a[:, :3])
    y, _ = forward(q, p, turn.apply(h) * (1 + a[:, 3:]), turn.apply(w), R, c + dx[:3])
    np.testing.assert_allclose(y - z, G @ dx, atol=2.0e-12)


def test_exact_mass_ambiguity_at_tip_and_off_path_witness():
    w, h, q, R = sample()
    p = np.arange(-1, 4)
    for path, T, L, basis in design(q, R, h, w, p):
        B = (T @ L)[:, 1:].reshape(-1, L.shape[-1])
        # The two projected coordinates exclude an unknown slide along x.
        if len(path) == 5:
            z = np.r_[1.0, np.zeros(3), -matvec(basis.swapaxes(1, 2), h).ravel()]
            np.testing.assert_allclose(L @ z, 0.0, atol=2.0e-14)
            assert np.linalg.matrix_rank(B) == B.shape[1] - 1
        else:
            assert np.linalg.matrix_rank(B) == B.shape[1]


def test_moving_slot_can_be_eliminated_before_regression():
    w, h, q, R = sample()
    p = np.array([-1, 0, 1, 0, 3])
    _path, T, L, _basis = list(design(q, R, h, w, p))[2]
    rng = np.random.default_rng(631)
    x = rng.normal(size=L.shape[-1])
    s = np.array([1.0, -2.0, 0.23])
    s /= np.linalg.norm(s)
    unmeasured = rng.normal(size=len(q))
    Y = (T @ L) @ x + unmeasured[:, None] * s
    Z = (T @ L).reshape(len(q), -1)
    E = Y - Z @ np.linalg.lstsq(Z, Y, rcond=1.0e-8)[0]
    U = np.linalg.svd(E, full_matrices=False)[2]
    np.testing.assert_allclose(abs(U[0] @ s), 1.0, atol=1.0e-11)
    fit = np.linalg.lstsq(
        (U[1:] @ T @ L).reshape(-1, len(x)), (Y @ U[1:].T).ravel(), rcond=None
    )[0]
    np.testing.assert_allclose(fit, x, atol=1.0e-10)


def test_reports_and_branch_accounting():
    def read(name):
        return json.loads(Path("weave", name + ".json").read_text())

    main, grips = read("scores"), read("grips")
    assert len({r["seed"] for r in main + grips}) == 264
    groups = aggregate(main)
    stats = summary(grips)
    assert stats == read("intervention")
    for group, row in groups.items():
        for name in ("early", "late"):
            d = row[name]
            assert (
                sum(d[k] for k in ("budget", "wins", "false_stops", "load_refusal"))
                + row["empty_refusal"]
                == row["n"]
            )
            old = read("report")[group][name]
            assert d["wins"] == old["wins"]
            np.testing.assert_allclose(d["ci"], old["ci"])
    assert stats["chosen"] == stats["base"]
