import numpy as np
import pytest

from spindle.policy import LIMIT, Wait, ancestry, fit, infer, perform
from spindle.rig import Machine
from spindle.signal import COUNT, stroke


@pytest.mark.parametrize("family", ["random", "grid", "fork", "chain"])
def test_exact_inverse(family):
    m = Machine(2, family, 0.0)
    channels = []
    for loaded in (False, True):
        cmd = stroke(m.n, loaded)
        y = m.sense(cmd)
        channels.append(fit(y, m.n, 0.0, loaded))
        _, z, _, _ = channels[-1]
        paths = ancestry(m.parent)
        mass = m.mass.copy()
        mass[m.tip] += m.load * loaded
        overlap = (paths.T * mass) @ paths
        assert np.allclose(
            z, m.gain * overlap * np.outer(m.v.conj(), m.v), atol=1.0e-10, rtol=0
        )
    body = infer(*channels)
    assert np.array_equal(body.parent, m.parent) and body.tip == m.tip
    assert np.allclose(body.axes, m.v / m.p, atol=1.0e-9, rtol=0)
    assert np.allclose(body.mass, m.mass / m.load, atol=1.0e-8, rtol=0)
    q, bound = body.plan(m.goal)
    assert m.errors(q, m.goal).max() <= bound < LIMIT
    with pytest.raises(Wait):
        infer(channels[0], channels[0])


def test_indistinguishable_linear_response_and_tight_bound():
    records = []
    for family in ("fork", "chain"):
        m = Machine(7, family, 0)
        for loaded in (False, True):
            # One run contains three scaled versions of the same arbitrary jets.
            sample = stroke(m.n, loaded)[::4]
            block = np.zeros((COUNT + 1, 3, 5))
            for i, x in enumerate([0.0, 1.0, -1.0]):
                segment = block[i * len(sample) : (i + 1) * len(sample)]
                segment[:] = sample
                segment[:, :, 1:] *= x
            u, v, w = m.sense(block)[: 3 * len(sample)].reshape(3, -1)
            records.append((u, v - w, v + w - 2 * u))
        # q with minimal joint worst-case error. A supplies common -y, C adds 2y.
        c = m.tip
        b = m.parent[c]
        a = m.parent[b]
        (d,) = set(range(4)) - {a, b, c}
        g = m.goal
        q = np.zeros(4)
        q[[a, b, c, d]] = [-g.imag, 2 * g.real / 3, 2 * g.imag, -4 * g.real / 3]
        q *= abs(m.p / m.v)
        assert max(abs(q)) < 1
        assert np.isclose(max(m.errors(q, g)), abs(g.real) / 3)
    for i in range(2):
        assert np.allclose(records[i][:2], records[i + 2][:2], atol=1e-11, rtol=0)
        assert np.linalg.norm(records[i][2] - records[i + 2][2]) > 1.0


def test_unknown_noise_high_abstain():
    m = Machine(15, "grid", 0.1)
    h = perform(m.n, m.goal, m.sigma, m.sense)
    assert h[-1][1] != "go"
    assert np.max(abs(m.record[-1][0][-1, 0, 1:])) < 1.0e-12


def test_refit_uses_common_parameters():
    from spindle.refit import perform_refit

    m = Machine(19, "grid", 0.0001)
    state, body, options = perform_refit(m.n, m.goal, m.sigma, m.sense)
    assert state in options
    assert np.array_equal(body.parent, m.parent)
    assert max(m.errors(options[state][0], m.goal)) <= LIMIT
    assert m.tick == 2 * (COUNT + 1)


def test_released_cohorts():
    from spindle import outcomes, report

    data = report.rows()
    extra = outcomes.rows()
    ids = [(r["seed"], r["family"]) for r in data + extra if not r.get("retrospective")]
    assert len(ids) == len(set(ids)) == 576
    assert sum(r.get("retrospective", False) for r in extra) == 64
    assert report.summary(data)["both"] == 32
    assert outcomes.summary(extra)["harder"]["wrong_tree_or_tip"] == 1
