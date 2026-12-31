"""Evidence checks with no vendor model or simulator rollout."""

import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from glide.witness import exact_rank
from orbit.adaptive import decide, infer
from orbit.count import queries, representatives, witness
from orbit.identify import discover
from orbit.paired import select
from orbit.report import DATA, read, report


def test_circle_with_clutter_and_wrong_port_order():
    q = np.array([[0.0, 0.0], [0.29, -0.52], [-0.47, 0.22]])
    a = np.array([0.3, 0.2, 0.07])
    b = np.array([0.25, 0.27, 0.4])
    o = np.array([0.2, 0.1, -0.08])

    def scene(row):
        parent = Rotation.from_rotvec([0.0, 0.0, -0.81 * row[1]])
        child = Rotation.from_rotvec([1.07 * row[0], 0.0, 0.0])
        return parent.apply(a), parent.apply(child.apply(b - o) + o)

    clouds = [
        np.array([*scene(z), [0.1 + 0.04 * j, 0.24, 0.17]])[
            [j, (j + 1) % 3, (j + 2) % 3]
        ]
        for j, z in enumerate(q)
    ]
    body, indices, tip, *_ = discover(clouds, q, 1, 0.0)
    assert body.labels == [(0, 1, 1, "R"), (1, 2, 0, "R")]
    np.testing.assert_array_equal(indices, [[0, 1], [2, 0], [1, 2]])
    assert tip == 2
    new = np.array([-0.41, 0.52])
    np.testing.assert_allclose(body.forward(new)[0][1:], scene(new), atol=1e-10)
    with pytest.raises(ValueError, match="opposite"):
        discover(clouds, abs(q), 1, 0.0)
    with pytest.raises(ValueError, match="missing"):
        discover([clouds[0][:1], *clouds[1:]], q, 1, 0.0)


def test_adaptive_controller_no_shape_inputs():
    with np.load(DATA / "adaptive/101044.npz", allow_pickle=False) as packet:
        assert set(packet.files) == {
            "cloud0",
            "cloud1",
            "cloud2",
            "measurements",
            "target",
            "goal",
        }
        b, ids, tip, end = infer(packet)
        x = packet["measurements"]
        prior, d = decide(b, tip, packet["goal"], end, x[:-1])
        program, c = decide(b, tip, packet["goal"], end, x)
    assert (
        prior is None
        and d["why"] == "ambiguous"
        and d["previous"] < 1.0e-7
        and d["future"] > 0.01
    )
    assert c["why"] == "commit" and program[1].shape == (1900, 8)
    r = next(r for r in read("adaptive") if r["seed"] == 101044)
    np.testing.assert_array_equal(ids, r["ids"])
    assert [list(e) for e in b.labels] == r["labels"]


def test_same_five_vectors_different_decisions():
    with np.load(DATA / "paired/102000.npz", allow_pickle=False) as p:
        x = p["measurements"][:5]
        clouds = [p[f"cloud{i}"] for i in range(3)]
        geom = np.stack([np.zeros(10), x[1, 0], x[3, 0]])
        b, ids, *_ = discover(clouds, geom, int(p["targets"][0]), 0.0)
        verdicts = []
        covered = []
        for target, goal in zip(p["targets"], p["goals"], strict=True):
            local, t, ports, end = select(
                b, ids, {"target": target, "goal": goal, "measurements": x}
            )
            covered.extend(ports)
            _, d = decide(local, t, goal, end, x[:, :, ports])
            verdicts.append(d["why"])
    assert sorted(covered) == list(range(10))
    assert verdicts == ["commit", "ambiguous", "ambiguous"]


def test_rational_witness_coverage():
    rows = json.loads((DATA / "ranks.json").read_text())
    reps = [list(representatives(n)) for n in range(1, 7)]
    assert list(map(len, reps)) == [1, 1, 2, 4, 9, 20]
    assert [tuple(r["parents"]) for r in rows] == [p for group in reps for p in group]
    for r in rows:
        n = len(r["parents"])
        assert (queries(n) - 1) * n < r["rank"] == 10 * n - 5 <= queries(n) * n
    assert exact_rank(witness((-1, 0), 2208)) == 15


def test_no_removed_trials():
    assert report() == json.loads((DATA / "report.json").read_text())
    for name, start, n in [
        ("results", 97000, 32),
        ("ten", 99000, 32),
        ("approach", 100000, 32),
        ("adaptive", 101000, 48),
        ("paired", 102000, 16),
    ]:
        seeds = list(range(start, start + n))
        if name == "results":
            seeds.extend(range(98000, 98032))
        assert [row["seed"] for row in read(name)] == seeds
        for seed in seeds:
            assert (
                DATA / ("packets" if name == "results" else name) / f"{seed}.npz"
            ).is_file()
