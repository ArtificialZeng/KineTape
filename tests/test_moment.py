import json
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")

from moment.compact import chart, fit
from moment.law import UP, law
from stranger.sense import Body, Frame, Limits


def hinge(axis=(0.0, 1.0, 0.0)):
    frame = Frame(
        np.zeros(1),
        np.tile(np.eye(3), (2, 1, 1)),
        np.array([[0.0, 0.0, 0.0], [0.1, 0.0, 0.0]]),
        None,
    )
    return Body(
        frame,
        [(0, 1, 0, "R", np.array(axis), np.zeros(3), 0.0, 0.0)],
        Limits(rho=0, alpha=0),
    )


def test_different_mass_same_static_law_for_every_attitude():
    arm = hinge()
    # Same first moment, 0.09*0.12 == 0.18*0.06, with the marker at 0.10.
    a = np.array([0.09, 0.09 * 0.02, 0.0, 0.0, 0.45])
    b = np.array([0.18, -0.18 * 0.04, 0.0, 0.0, 0.45])
    for q in np.linspace(-0.65, 0.65, 7):
        z = np.array([q])
        F, _ = law(arm, z, arm.forward(z))
        np.testing.assert_allclose(F @ a, F @ b, atol=1e-12)


def test_three_generic_but_not_two_upright_poses():
    body = hinge()
    theta = np.array([0.013, -0.009, 0.65])

    def sample(q):
        u = np.array([q])
        return u, UP, np.r_[1.0, UP] @ chart(body, u, theta)

    samples = [sample(x) for x in (0.16, -0.40, 0.59)]
    with pytest.raises(ValueError):
        fit(body, samples[:2])
    actual, _ = fit(body, samples)
    np.testing.assert_allclose(actual, theta, atol=1.0e-11)


def test_vertical_hinge_never_learns_transverse_gravity_from_upright_only():
    body = hinge((0.0, 0.0, 1.0))
    theta = np.array([0.013, -0.009, 0.65])
    data = []
    for q in np.linspace(-0.75, 0.75, 12):
        u = np.array([q])
        data.append((u, UP, np.r_[1.0, UP] @ chart(body, u, theta)))
    with pytest.raises(ValueError):
        fit(body, data)
    for z in np.eye(3)[:2]:
        data.append((u, z, np.r_[1.0, z] @ chart(body, u, theta)))
    np.testing.assert_allclose(fit(body, data)[0], theta, atol=1.0e-11)


def test_archived_adversaries_reach_sphere_maximum():
    data = Path(__file__).resolve().parents[1] / "moment/data/cases.jsonl"
    for line in data.read_text().splitlines():
        arms = json.loads(line)
        for arm in arms.values():
            if "test" not in arm:
                continue
            t = arm["test"]
            delta = np.array([t["constant"], *t["coefficients"]]) - np.array(t["audit"])
            worst = abs(delta[0]) + np.linalg.norm(delta[1:], axis=0)
            np.testing.assert_allclose(worst, t["error"], atol=1e-12)
            assert max(abs(np.r_[1.0, t["up"]] @ delta)) == pytest.approx(max(worst))
            assert (worst <= np.array(t["radius"])).all()


def test_three_poses_predict_new_pose_in_unseen_gravity():
    pytest.importorskip("mujoco")
    from moment.three import test as trial

    item = trial(661, 8, "branch")
    assert item["graph"] and item["worst"] < 1e-6
