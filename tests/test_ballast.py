import json

import numpy as np
import pytest

from ballast.policy import cancel, steps
from ballast.report import BASE, lower, report, rows
from spindle.policy import Wait


@pytest.mark.parametrize("opposite", [True, False])
def test_universal_movement_for_continuum(opposite):
    rng = np.random.default_rng(811)
    for _ in range(50):
        phase = np.exp(1j * rng.uniform(-np.pi, np.pi))
        goal = 0.02 * np.exp(1j * rng.uniform(-np.pi, np.pi))
        rho = rng.uniform(1.91, 2.22)
        t = np.linspace(1 / 7.5, 1 / 2.4, 161)
        p = phase * (0.06 / t if opposite else 0.23 * np.ones(len(t)))
        f, s = (1 - t) * p, t * p
        end, W, stretch = cancel(f[[0, -1]], s[[0, -1]], rho, goal)
        X = f * end - (rho - 1) * s * W
        np.testing.assert_allclose(X, goal, atol=1e-13)
        assert abs(end) < 1e-13 if opposite else abs(phase * 0.23 * end - goal) < 1e-13
        assert min(abs(f * end - goal)) > 0.001
        progress = 0.0
        for q in steps(stretch):
            trough = progress * goal + (f - (rho - 1) * s) * (q - progress) * W
            assert np.min((trough / goal).real) >= -0.660001
            assert max(abs((trough / goal).imag)) < 1e-10
            progress = q
        assert progress == 1.0


def test_no_gain_change_cannot_cancel():
    with pytest.raises(Wait):
        cancel(np.array([1, 2]), np.array([1, 1]), 1.0, 0.02)


def test_paired_records():
    data = rows()
    assert len({(r["seed"], r["layout"]) for r in data}) == 72
    for r in data:
        assert lower(r) > 1.0
        a, b = r["worlds"]
        assert a["theta"] < b["theta"]
        assert [v[0] for v in a["events"]] == [v[0] for v in b["events"]]
        for m in (a, b):
            for key in ("active", "off"):
                s = m[key]
                if s["success"]:
                    assert max(s["placement"], s["final"]) <= 0.001
                    assert max(s["turn"], s["heading"]) <= 0.006
                    assert s["peak_drift"] <= 0.002 and s["tube"] <= 0.02
    assert json.loads(json.dumps(report(data))) == json.loads(
        (BASE / "report.json").read_text()
    )


def test_perturbations_match_receiver_and_command_budget():
    d = [r for r in rows() if r["noise"] == 1]
    shifts = json.loads((BASE / "shift.json").read_text())
    local = json.loads((BASE / "adapt.json").read_text())
    assert len(shifts) == len(local) == len(d) == 48
    for r, s, t in zip(d, shifts, local, strict=True):
        assert all(r[k] == s[k] == t[k] for k in ["seed", "layout"])
        assert (
            t["kg"]
            == s["variants"]["same_kg"]["helper"]
            == r["worlds"][r["source"]]["extra_kg"]
        )
        assert len(t["events"]) <= 128
        for u in [t["score"], *s["variants"].values()]:
            assert u["success"] == (
                max(u["placement"], u["final"]) <= 0.001
                and u["tube"] <= 0.02
                and max(u["turn"], u["heading"]) <= 0.006
                and u["peak_drift"] <= 0.002
            )
