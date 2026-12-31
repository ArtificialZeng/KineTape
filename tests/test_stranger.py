import subprocess
import sys

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")

from stranger.replay import decide, record
from stranger.sense import Frame, Limits, detect


def test_noisy_transcript_without_truth_or_simulator():
    row = record(85022)
    pi, actions = decide(row["active"]["observations"], Limits())
    assert [a.info["phase"] for a in actions] == [
        "start",
        "steer",
        "discriminate",
        "execute",
    ]
    assert set(pi.body.labels) == {tuple(t) for t in row["truth"]["edges"]}
    assert actions[-2].info["bound"] > pi.lim.force >= actions[-1].info["bound"]
    np.testing.assert_allclose(actions[-1].feed, row["active"]["feed"], atol=1e-7)
    assert len(pi.body.labels) == 10
    script = "from stranger.replay import decide; import sys; assert 'mujoco' not in sys.modules"
    subprocess.run([sys.executable, "-c", script], check=True)


def test_hidden_motion_through_a_parallel_slide_chain_is_ambiguous():
    # Two different trees produce identical data along a quadratic curve.
    # All five ports have distinct two-reading ratios.
    def pose(t):
        q = t + t * t * np.array([1, 2, 3, 6, 7])
        a, b, c, d, e = q
        x = np.array([0, a, b, c, a + e, c + d])
        np.testing.assert_allclose(x[-2:], [b + d, b + e], atol=1e-14)
        p = np.column_stack([x, np.arange(6) * 0.06, np.zeros(6)])
        return Frame(q, np.tile(np.eye(3), (6, 1, 1)), p, q)

    f0 = pose(0)
    history = [pose(0.1), pose(0.17)]
    assert len(set(np.round(history[1].q / history[0].q, 7))) == 5
    model, stats = detect(f0, history, Limits())
    assert model is None
    assert stats["hypotheses"] > 5
    obs = pose(0.0)
    # An off-curve joint observation breaks all residual pair aliases.
    obs.q[:] = [0.02, -0.07, 0.08, 0.051, 0.12]
    a, b, c, d, e = obs.q
    obs.p[:, 0] = [0, a, b, c, a + e, c + d]
    body, _ = detect(f0, [*history, obs], Limits())
    assert body is not None
    assert (1, 4, 4, "P") in body.labels


def test_an_unobserved_motor_blocks_the_tree():
    frame = Frame(np.zeros(2), np.tile(np.eye(3), (3, 1, 1)), np.zeros((3, 3)), None)
    model, _ = detect(frame, [frame, frame], Limits())
    assert model is None


def test_dynamic_regressor_against_ideal_transitions():
    pytest.importorskip("mujoco")
    from stranger.ticks import test as identify

    data = identify(715, 7, "fork")["exact"]
    assert data["graph"]
    assert data["gain"] < 1e-9
    assert data["mass"] < 1e-5
    assert data["spring"] < 0.01


def test_observation_envelopes_and_runtime_hold():
    for seed in (83000, 85004, 85016, 85034):
        d = record(seed)
        a = d["active"]
        assert a["passed"] and a["probes"] >= 2
        assert a["bounds_valid"] and a["hold"]["worst_goal"] <= 0.002
        assert a["parameter_miss"] <= 1e-8
        if seed >= 85000:
            assert a["dynamic_ratio"] <= 1
            assert all(move["speed"] > 0.001 for move in a["movement"][:-1])
    refused = record(84000)["active"]
    assert not refused["executed"] and refused["stop"] == "insufficient"
