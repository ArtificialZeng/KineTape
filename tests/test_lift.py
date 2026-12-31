"""Check a changed stop, a common-program arm pair and all records."""

import json

import numpy as np

from lift.control import Planner
from lift.report import DATA, paired, read, summary
from lift.risk import screen


def test_second_observation_can_actually_change_the_program():
    with np.load(DATA / "pose/packets/106012.npz", allow_pickle=False) as p:
        pl = Planner(p)
        path, u, info = pl.after_one(p["a1"])
        assert info["allow"] and not screen(pl.s, path, u)["accept"]
        np.testing.assert_allclose(pl.second(), p["u2"], atol=1e-7)
        programs = []
        for field in ("a2", "other_a2"):
            pl.identify(p[field])
            key, options = pl.choose()
            assert key in ("direct", "lift")
            programs.append(options[key][1])
        assert np.max(abs(programs[0] - programs[1])) > 1e-4


def test_fixed_endpoints_and_shared_arm_program():
    with np.load(DATA / "packets/105007.npz", allow_pickle=False) as p:
        pl = Planner(p)
        _, _, info = pl.after_one(p["a1"])
        assert not info["allow"]
        pl.second()
        pl.identify(p["a2"])
        key, options = pl.choose()
        assert key == "lift"
        q, v, a = options[key][0]
        raw = options["direct"][0][0]
        np.testing.assert_allclose(q[[0, -1]], raw[[0, -1]], atol=1e-12)
        np.testing.assert_allclose(q[1:], q[:-1] + 0.0005 * v[1:], atol=1e-12)
        np.testing.assert_allclose(v[1:], v[:-1] + 0.0005 * a[:-1], atol=1e-12)
        assert options[key][2]["gap"] < options["direct"][2]["gap"]


def test_every_attempt_counts_once_and_declines_stay_declined():
    for folder, start in [
        (DATA, 105000),
        (DATA / "pose", 106000),
        (DATA / "robust", 107000),
    ]:
        rows = read(folder)
        assert [r["seed"] for r in rows] == [
            start + 4 * i + j for i in (0, 1, 2, 3, 4, 6, 7) for j in range(4)
        ]
        out = summary(rows) if start == 105000 else paired(rows)
        assert out == json.loads((folder / "summary.json").read_text())
        for r in rows:
            with np.load(
                folder / "packets" / f"{r['seed']}.npz", allow_pickle=False
            ) as p:
                assert "mass" not in p and "model" not in p
                if r.get("chosen") == "one":
                    assert "a2" not in p
                if r.get("changed"):
                    assert "other_a2" in p
    assert paired(read(DATA / "pose"))["denied"] == 3
